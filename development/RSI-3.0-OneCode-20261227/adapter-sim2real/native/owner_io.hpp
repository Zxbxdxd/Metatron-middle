#pragma once
// All paths are local files. The control thread is the only producer.
// The consumer never handles an actuator, a sample source, or a control key.
#include <atomic>
#include <array>
#include <cstring>
#include <chrono>
#include <fstream>
#include <thread>
#include <vector>
#include <filesystem>

namespace station {
using namespace field;

template<size_t Capacity=4096> struct ReturnLog {
    static constexpr size_t bytes=1208;
    enum Stream : uint8_t { PolicyStream = 0, WireStream = 1, VioStream = 2 };
    struct Record {unsigned length; uint8_t stream; std::array<char,bytes> data;};
    std::vector<Record> storage;
    alignas(64) std::atomic<size_t> head{0};
    alignas(64) std::atomic<size_t> tail{0};
    std::atomic<bool> failure{false};
    size_t high_water=0;
    std::ofstream inputs,wires,vios;
    std::jthread writer;
    explicit ReturnLog(const std::filesystem::path& dir):
        storage(Capacity),inputs(dir/"policy.bin",std::ios::binary),
        wires(dir/"writes.bin",std::ios::binary),
        vios(dir/"vio_ticks.bin",std::ios::binary){
        check(inputs && wires && vios,"journal_open");
        writer=std::jthread([this](std::stop_token stop){
            CpuScope io(cpu_group(7,2));
            for(;;){
                const bool last=stop.stop_requested();
                const auto begin=tail.load(std::memory_order_relaxed);
                const auto end=head.load(std::memory_order_acquire);
                if(begin==end){
                    if(last)break;
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                    continue;
                }
                for(auto i=begin;i<end;++i){
                    auto& row=storage[i%Capacity];
                    auto& f=(row.stream==WireStream)?wires:((row.stream==VioStream)?vios:inputs);
                    f.write(row.data.data(),row.length);
                    if(!f){failure.store(true,std::memory_order_release);return;}
                }
                tail.store(end,std::memory_order_release);
            }
            inputs.flush();wires.flush();vios.flush();
            if(!inputs||!wires||!vios)failure.store(true,std::memory_order_release);
        });
    }
    // Leave space for an in-flight event, a policy record, vio record and damping.
    void available() const{
        static_assert(Capacity>64);
        check(!failure.load(std::memory_order_acquire),"journal_write_failure");
        check(head.load(std::memory_order_relaxed)-tail.load(std::memory_order_acquire)<Capacity-64,
              "journal_backpressure");
    }
    template<class T> void push(const T& item,uint8_t stream){
        static_assert(std::is_trivially_copyable_v<T> && sizeof(T)<=bytes);
        const auto i=head.load(std::memory_order_relaxed);
        const auto used=i-tail.load(std::memory_order_acquire);
        check(used<Capacity,"journal_full");
        auto& row=storage[i%Capacity];
        row.stream=stream;row.length=sizeof(T);
        std::memcpy(row.data.data(),&item,sizeof item);
        high_water=std::max(high_water,used+1);
        head.store(i+1,std::memory_order_release);
    }
    void finish(){
        if(writer.joinable()){writer.request_stop();writer.join();}
        check(!failure.load() && head.load()==tail.load() && inputs && wires && vios,"journal_incomplete");
    }
};

// The previous inline power/link check ran at 100 ms intervals. Stale,
// failed or never-started observations are invalid even if the probe stalls.
struct LinkHealth {
    static constexpr Ns lifetime=100*ms;
    std::atomic<Ns> began{0},longest{0},polls{0};
    std::atomic<bool> lost{false};
    std::exception_ptr cause;
    std::jthread reader;
    template<class Probe> void start(Probe probe){
        check(!reader.joinable() && !began.load(),"health_probe_restarted");
        const Ns start=now();probe();began.store(start);polls.store(1);
        reader=std::jthread([this,probe](std::stop_token stop){
            CpuScope io(cpu_group(9,2));
            while(!stop.stop_requested()){
                std::this_thread::sleep_for(std::chrono::milliseconds(40));
                if(stop.stop_requested())break;
                const Ns t=now();
                try{probe();}
                catch(...){cause=std::current_exception();lost.store(true,std::memory_order_release);return;}
                const Ns done=now();
                longest.store(std::max(longest.load(),done-t),std::memory_order_relaxed);
                // A gap cannot be concealed by publishing a delayed success.
                if(done-began.load()>=lifetime){lost.store(true,std::memory_order_release);return;}
                began.store(t,std::memory_order_release);
                ++polls;
            }
        });
    }
    bool current(Ns t) const{
        const Ns at=began.load(std::memory_order_acquire);
        return at>0 && t-at<lifetime && !lost.load(std::memory_order_acquire);
    }
    void verify(Ns t) const{
        if(lost.load(std::memory_order_acquire) && cause)std::rethrow_exception(cause);
        check(current(t),"external_power_or_carrier_check_stale");
    }
};

struct OwnerTiming {
    enum Segment {sleep,terminal,ownership,links,feedback,projection,task,
                  inference,dispatch,hold,request,other,total};
    static constexpr const char* names[]={"wait","terminal","ownership","links","feedback",
        "projection","task","policy_receive","policy_commit","hold","policy_request","other"};
    struct Span{Ns began=0,elapsed=0,last_sent=0,seq=0,cpu=-1;};
    std::array<Span,total> peak{};
    Ns since=0,seq=0,previous=0;
    Segment stage=other;
    void mark(Segment next,Ns sent=0,Ns state=0){
        const Ns t=now();
        if(since && t-since>peak[stage].elapsed)
            peak[stage]={since,t-since,previous,seq,sched_getcpu()};
        if(sent)previous=sent;
        if(state)seq=state;
        since=t;stage=next;
    }
    void save(const std::filesystem::path& dir,const LinkHealth& hw,const ReturnLog<>& log)const{
        std::ofstream file(dir/"owner-timing.json");
        file<<"{\"schema\":\"r1-owner-timing/1\",\"queued\":"<<log.head.load()
            <<",\"written\":"<<log.tail.load()<<",\"peak_pending\":"<<log.high_water
            <<",\"health_polls\":"<<hw.polls.load()<<",\"health_peak_ns\":"<<hw.longest.load()
            <<",\"peak\":{";
        for(int i=0;i<total;i++){
            const auto& p=peak[i];
            if(i)file<<',';
            file<<'"'<<names[i]<<"\":{\"begin_ns\":"<<p.began<<",\"elapsed_ns\":"<<p.elapsed
                <<",\"last_sent_ns\":"<<p.last_sent<<",\"seq\":"<<p.seq<<",\"cpu\":"<<p.cpu<<'}';
        }
        file<<"}}\n";file.close();check(bool(file),"owner_timing_incomplete");
    }
};
} // namespace station
