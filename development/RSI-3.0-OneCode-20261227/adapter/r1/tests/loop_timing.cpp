// Local latency probe. Two processes, IPv4 loopback, no multicast, no device types,
// no operator files or received task data. Neither process can select another topic.
#include <unitree/idl/go2/VoxelMapCompressed_.hpp>
#include <dds/dds.hpp>
#include <fcntl.h>
#include <array>
#include <atomic>
#include <chrono>
#include <cstring>
#include <iostream>
#include <fstream>
#include <string>
#include <thread>
#include <sched.h>
#include <sys/prctl.h>
#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>
using Packet=unitree_go::msg::dds_::VoxelMapCompressed_;
using namespace dds::core::policy;
using namespace std::chrono_literals;
using Ns=int64_t;
using Reader=dds::sub::DataReader<Packet>;
using Writer=dds::pub::DataWriter<Packet>;
constexpr Ns ms=1000000;
Ns ns(clockid_t id=CLOCK_MONOTONIC){
    timespec t{}; if(clock_gettime(id,&t))throw std::runtime_error("clock");
    return Ns(t.tv_sec)*1000000000+t.tv_nsec;
}
void require(bool good,const char* msg){if(!good)throw std::runtime_error(msg);}
void until(Ns t){
    timespec tp{t/1000000000,t%1000000000};int rc;
    do{rc=clock_nanosleep(CLOCK_MONOTONIC,TIMER_ABSTIME,&tp,nullptr);}while(rc==EINTR);
    require(!rc,"sleep");
}
cpu_set_t allowed{};
void pin(std::initializer_list<int> group){
    if(!group.size()){require(sched_setaffinity(0,sizeof allowed,&allowed)==0,"restore");return;}
    cpu_set_t mask;CPU_ZERO(&mask);
    for(auto i:group){require(CPU_ISSET(i,&allowed),"unavailable cpu");CPU_SET(i,&mask);}
    require(!sched_setaffinity(0,sizeof mask,&mask),"affinity");
}
constexpr int domain=173;
std::string config(bool peer){
    std::string addr=peer?"50660":"50662";
    std::string index=peer?"1":"0";
    return "<CycloneDDS><Domain Id=\"173\"><General><Interfaces>"
        "<NetworkInterface address=\"127.0.0.1\"/></Interfaces><AllowMulticast>false</AllowMulticast>"
        "</General><Discovery><ParticipantIndex>"+index+"</ParticipantIndex><Peers>"
        "<Peer Address=\"127.0.0.1:"+addr+"\"/></Peers></Discovery></Domain></CycloneDDS>";
}
struct Link {
    dds::domain::DomainParticipant dp;
    dds::pub::Publisher pub;
    dds::sub::Subscriber sub;
    dds::topic::Topic<Packet> input,output;
    Link(bool peer,const std::string& label):dp(domain,
        dds::domain::DomainParticipant::default_participant_qos(),nullptr,dds::core::status::StatusMask::none(),config(peer)),
        pub(dp),sub(dp),input(dp,label+"_ticks"),output(dp,label+"_blocks"){}
    auto qos(){return sub.default_datareader_qos()<<Reliability::BestEffort()<<History::KeepLast(64);}
};
struct Arrival:dds::sub::NoOpDataReaderListener<Packet> {
    std::atomic<Ns> latest{},scheduled{},samples{},peak_gap{};
    void on_data_available(Reader& reader)override{
        auto batch=reader.take();
        for(auto& v:batch)if(v.info().valid()){
            const Ns t=ns(),last=latest.load();
            if(last)peak_gap.store(std::max(peak_gap.load(),t-last));
            scheduled.store(v.data().src_size());
            latest.store(t);
            samples++;
        }
    }
};
void feed(const std::string& label,int control){
    pin({18,19});
    Link a(true,label);
    Reader received(a.sub,a.output,a.qos());
    Writer state(a.pub,a.input,a.pub.default_datawriter_qos()<<Reliability::BestEffort()<<History::KeepLast(1));
    Packet p;
    p.data().resize(1984);
    const auto end=ns()+10'000*ms;
    while(state.publication_matched_status().current_count()<1){
        require(ns()<end,"input discovery");std::this_thread::sleep_for(5ms);
    }
    pin({20,21});
    require(!prctl(PR_SET_TIMERSLACK,1UL),"timer");
    Ns limit=ns()+1'800'000*ms,target=ns();
    while(ns()<limit){
        char close;
        if(read(control,&close,1)>=0)break;
        p.src_size(ns());state.write(p);
        auto batch=received.take();
        target=std::max(target+ms,ns()+1);
        until(target);
    }
}
struct Row {
    Ns begin,end,run,wake,previous,rx,ready,after,num;
    long nv,ni,faults;
    int c0,c1;
};
void test(const std::string& name,const std::string& label,int seconds){
    pin({16,17});
    Arrival rx;
    Link a(false,label);
    Reader r(a.sub,a.input,a.qos(),&rx,dds::core::status::StatusMask::data_available());
    Reader monitor(a.sub,a.output,a.qos());
    Writer w(a.pub,a.output,a.pub.default_datawriter_qos()
        <<Reliability::Reliable(dds::core::Duration::from_millisecs(1))<<History::KeepLast(1));
    Packet sample;
    sample.data().resize(960);
    const auto limit=ns()+10'000*ms;
    while(w.publication_matched_status().current_count()!=2 || rx.samples<100){
        require(ns()<limit,"reader discovery");std::this_thread::sleep_for(5ms);
    }
    require(!prctl(PR_SET_TIMERSLACK,1UL),"timer");
    std::vector<Row> log(size_t(seconds)*420);
    for(auto& row:log)row={};
    if(name=="base")pin({10,11});
    else if(name=="perf")pin({3,4});
    else if(name=="any")pin({});
    else throw std::runtime_error("profile");
    Ns start=ns(),next=start,last=0,t=0;
    size_t j=0;
    for(;;){
        std::this_thread::sleep_for(90us);
        auto batch=monitor.take();
        require(monitor.subscription_matched_status().current_count()==1,"local monitor");
        require(w.publication_matched_status().current_count()==2,"peer left");
        t=ns();
        if(t-start>Ns(seconds)*1000*ms)break;
        if(t<next)continue;
        const auto ready=rx.latest.load();
        if(ready<=last)continue;
        last=ready;sample.src_size(t);
        auto& data=log.at(j++);
        data.wake=t-next;data.previous=next;data.ready=ready;data.rx=rx.scheduled.load();
        rusage p{},q{};
        getrusage(RUSAGE_THREAD,&p);
        data.c0=sched_getcpu();const Ns run=ns(CLOCK_THREAD_CPUTIME_ID);
        data.begin=ns();
        w.write(sample);
        data.end=ns();
        data.run=ns(CLOCK_THREAD_CPUTIME_ID)-run;
        data.c1=sched_getcpu();
        getrusage(RUSAGE_THREAD,&q);
        data.nv=q.ru_nvcsw-p.ru_nvcsw;data.ni=q.ru_nivcsw-p.ru_nivcsw;
        data.faults=q.ru_minflt+q.ru_majflt-p.ru_minflt-p.ru_majflt;
        data.after=rx.latest.load();data.num=rx.samples.load();
        next=data.end+2500000;
    }
    r.listener(nullptr,dds::core::status::StatusMask::none());
    std::cout<<"begin_ns,return_ns,cpu_ns,wake_ns,ready_ns,source_ns,after_ns,samples,voluntary,preempted,faults,cpu_in,cpu_out\n";
    for(size_t i=0;i<j;++i){
        const auto& d=log[i];
        std::cout<<d.begin<<','<<d.end<<','<<d.run<<','<<d.wake<<','<<d.ready<<','<<d.rx<<','<<d.after<<','
                 <<d.num<<','<<d.nv<<','<<d.ni<<','<<d.faults<<','<<d.c0<<','<<d.c1<<'\n';
    }
    std::cerr<<name<<" duration_s="<<seconds<<" samples="<<rx.samples.load()<<" sent="<<j
             <<" rx_peak_ns="<<rx.peak_gap.load()<<" local_only=1\n";
}
int main(int argc,char**argv)try{
    require(argc==3,"usage: loop_timing base|perf|any seconds");
    const int seconds=std::stoi(argv[2]);
    require(seconds>0 && seconds<=600,"duration");
    unsetenv("CYCLONEDDS_URI");
    unsetenv("ROS_DOMAIN_ID");
    require(!sched_getaffinity(0,sizeof allowed,&allowed),"cpu mask");
    int p[2];
    require(!pipe2(p,O_CLOEXEC|O_NONBLOCK),"pipe");
    auto label="RSI_local_timing_"+std::to_string(getpid());
    pid_t pid=fork();
    require(pid>=0,"fork");
    if(!pid){
        close(p[1]);require(!prctl(PR_SET_PDEATHSIG,SIGTERM) && getppid()>1,"parent");
        feed(label,p[0]);return 0;
    }
    close(p[0]);
    try{test(argv[1],label,seconds);}
    catch(...){close(p[1]);waitpid(pid,nullptr,0);throw;}
    close(p[1]);int status;require(waitpid(pid,&status,0)==pid && WIFEXITED(status)&&WEXITSTATUS(status)==0,"child");
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 3;}

