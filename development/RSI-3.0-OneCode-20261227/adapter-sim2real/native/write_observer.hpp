#pragma once
// No command bytes, allocation, file or console I/O in the measurement path.
// The original host return stamp is taken before doing post-call accounting.
namespace station {
struct CallSample {
    Ns wall=0,cpu=-1,voluntary=-1,preemptions=-1,faults=-1,processor=-1;
    static CallSample read() noexcept {
        CallSample s;
        s.processor=sched_getcpu();
        rusage usage{};
        if(!getrusage(RUSAGE_THREAD,&usage)){
            s.voluntary=usage.ru_nvcsw;
            s.preemptions=usage.ru_nivcsw;
            s.faults=usage.ru_minflt+usage.ru_majflt;
        }
        timespec cpu{};
        if(!clock_gettime(CLOCK_THREAD_CPUTIME_ID,&cpu))s.cpu=Ns(cpu.tv_sec)*1000000000+cpu.tv_nsec;
        s.wall=now();
        return s;
    }
};
struct CallEvent {
    Ns number=0,kind=0,state=0,basis=0,phase=0,cursor=0;
    Ns start=0,before_api=0,end=0,observed=0,limit=0;
    Ns predicted_room=0,rx_before=0,rx_after=0,rx_core=-1;
    Ns cpu_ns=-1,voluntary=-1,preemptions=-1,faults=-1,cpu0=-1,cpu1=-1;
    bool returned=false,within_window=false;
    void output(std::ostream& f) const {
        f<<"{\"row\":"<<number<<",\"kind\":"<<kind<<",\"seq\":"<<state<<",\"basis\":"<<basis
         <<",\"phase\":"<<phase<<",\"cursor\":"<<cursor<<",\"review_begin_ns\":"<<start
         <<",\"api_begin_ns\":"<<before_api<<",\"api_end_ns\":"<<end<<",\"observed_ns\":"<<observed
         <<",\"deadline_ns\":"<<limit<<",\"begin_slack_ns\":"<<predicted_room
         <<",\"rx_before\":"<<rx_before<<",\"rx_after\":"<<rx_after<<",\"rx_core\":"<<rx_core
         <<",\"thread_cpu_ns\":"<<cpu_ns<<",\"voluntary\":"<<voluntary
         <<",\"preemptions\":"<<preemptions<<",\"faults\":"<<faults
         <<",\"cpu0\":"<<cpu0<<",\"cpu1\":"<<cpu1
         <<",\"returned\":"<<returned<<",\"within_window\":"<<within_window<<'}';
    }
};
struct WriteObserver {
    static constexpr size_t capacity=96;
    static constexpr Ns interest=500000;
    std::array<CallEvent,capacity> slow{};
    CallEvent last{},longest{};
    Ns count=0,slow_count=0,migrations=0,max_cpu=0,max_pre=0;
    static Ns delta(Ns x,Ns y) noexcept{return x<0||y<x?-1:y-x;}
    void finish(CallEvent event,const CallSample& start,const CallSample& end,
                Ns last_rx,Ns core,bool reviewed) noexcept {
        event.number=++count;
        event.observed=end.wall;
        event.rx_after=last_rx;
        event.rx_core=core;
        event.cpu_ns=delta(start.cpu,end.cpu);
        event.voluntary=delta(start.voluntary,end.voluntary);
        event.preemptions=delta(start.preemptions,end.preemptions);
        event.faults=delta(start.faults,end.faults);
        event.cpu0=start.processor;
        event.cpu1=end.processor;
        event.within_window=reviewed;
        if(event.cpu0>=0 && event.cpu1>=0 && event.cpu0!=event.cpu1)++migrations;
        max_cpu=std::max(max_cpu,event.cpu_ns);
        max_pre=std::max(max_pre,event.before_api-event.start);
        last=event;
        const auto elapsed=event.end-event.before_api;
        if(event.returned && (!longest.number || elapsed>longest.end-longest.before_api))longest=event;
        if(!reviewed || elapsed>=interest || event.before_api-event.start>=interest)
            slow[(slow_count++)%capacity]=event;
    }
    void save(const std::filesystem::path& path,const HoldSchedule& holds,int writer_cpu,
              const InputSchedule& inputs={}) const {
        std::ofstream f(path/"writer-time.json");
        f<<std::boolalpha<<"{\"schema\":\"rsi3-writer-times/1\",\"scope\":\"body-position-only\""
         <<",\"calls\":"<<count<<",\"slow_count\":"<<slow_count<<",\"slow_threshold_ns\":"<<interest
         <<",\"retained\":"<<std::min<Ns>(capacity,slow_count)
         <<",\"migrations\":"<<migrations<<",\"max_thread_cpu_ns\":"<<max_cpu
         <<",\"max_precheck_ns\":"<<max_pre<<",\"owner_start_cpu\":"<<writer_cpu
         <<",\"input_schedule\":{\"windows\":"<<inputs.windows<<",\"drained\":"<<inputs.drained
         <<",\"peak_age_ns\":"<<inputs.max_age<<",\"peak_selected_age_ns\":"<<inputs.max_selected
         <<",\"hold_yields\":"<<holds.priority<<"}"
         <<",\"hold_schedule\":{\"deferred\":"<<holds.delayed<<",\"after_gap\":"<<holds.post_gap
         <<",\"small_window\":"<<holds.small_window<<",\"prior_slot\":"<<holds.prior_slot
         <<",\"burst_windows\":"<<holds.drain_windows
         <<",\"coalesced_intervals\":"<<holds.coalesced
         <<",\"new_input\":"<<holds.fresh_after_defer<<"}"
         <<",\"longest\":";
        if(longest.number)longest.output(f);else f<<"null";
        f<<",\"last\":";
        if(count)last.output(f);else f<<"null";
        f<<",\"slow\":[";
        auto first=std::max<Ns>(0,slow_count-Ns(capacity));
        for(auto i=first;i<slow_count;++i){
            if(i>first)f<<',';
            slow[i%capacity].output(f);
        }
        f<<"]}\n";
        f.close();check(bool(f),"write_observation_incomplete");
    }
};
} // namespace station

