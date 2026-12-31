// Standalone g0001 owner. The NO_TX build never constructs or links a DDS writer.
#include "contract.hpp"
#include "r2_clock.hpp"
#include "r2_timing.hpp"
#include "grip_guard.hpp"
#include <cstdio>
#include <filesystem>
namespace field {
volatile sig_atomic_t quitting=0;
void signal_handler(int){quitting=1;}

void lock_file(int fd,const char* path){
    struct stat got{},expected{};
    check(fd>=3 && !fstat(fd,&got) && !lstat(path,&expected) && S_ISREG(got.st_mode) &&
          got.st_ino==expected.st_ino && got.st_dev==expected.st_dev &&
          !flock(fd,LOCK_EX|LOCK_NB),"operator_lock_missing");
}
struct Link{
    int fd;
    explicit Link(int socket):fd(socket){
        int type=0;socklen_t n=sizeof(type);ucred user{};
        check(!getsockopt(fd,SOL_SOCKET,SO_TYPE,&type,&n) && type==SOCK_SEQPACKET,"private_socket");
        n=sizeof(user);
        check(!getsockopt(fd,SOL_SOCKET,SO_PEERCRED,&user,&n) &&
              user.uid==getuid() && user.pid==getppid(),"wrong_parent");
    }
    void post(const void* data,size_t size){
        check(send(fd,data,size,MSG_DONTWAIT|MSG_NOSIGNAL)==ssize_t(size),"actor_link_lost");
    }
    template<class T> void post(const T& m){post(&m,sizeof(m));}
    bool read(Batch& b){
        auto n=recv(fd,&b,sizeof b,MSG_DONTWAIT|MSG_TRUNC);
        if(n<0 && (errno==EAGAIN||errno==EINTR))return false;
        check(n==sizeof b,"actor_reply_lost");return true;
    }
    bool ready(std::array<Ns,3>& r){
        auto n=recv(fd,r.data(),sizeof r,MSG_DONTWAIT|MSG_TRUNC);
        if(n<0 && (errno==EAGAIN||errno==EINTR))return false;
        check(n==sizeof r,"forecast_reply_lost");
        return true;
    }
    bool alive(){
        pollfd p{fd,POLLIN,0};
        return poll(&p,1,0)>=0 && !(p.revents&(POLLHUP|POLLERR|POLLNVAL));
    }
    // Wake directly on a policy reply. A short timeout also bounds the
    // intervals between independent ownership and terminal checks.
    void wait_for_reply(Ns limit,bool terminal){
        const Ns interval=std::min<Ns>(250000,limit-now());
        if(interval<=0)return;
        timespec delay{0,interval};
        pollfd events[2]{{fd,POLLIN,0},{0,POLLIN,0}};
        const int n=ppoll(events,terminal?2:1,&delay,nullptr);
        check(n>=0 || errno==EINTR,"actor_poll_failed");
        check(!(events[0].revents&(POLLHUP|POLLERR|POLLNVAL)),"actor_link_lost");
        if(terminal)check(!(events[1].revents&(POLLHUP|POLLERR|POLLNVAL)),"terminal_lost");
    }
};
struct Metrics{
    bool prompt_only=false;
    bool verify_standby=false;
    Sample admission_state{};
    Ns gaps_at_key=-1,first_prompt_ns=0,standby_end_ns=0,standby_valid_ns=0;
    Ns standby_pauses=0,standby_resumed=0,standby_ignored=0;
    std::vector<std::array<Ns,7>> standby_events;
    int body_matches=0;
    ReleaseLog release;
    Schedule pre{},run{},monitor{};
    Ns last_written=0,write_spacing_max=0,write_spacing_min=INT64_MAX;
    Ns kept=0,keep_attempts=0,discarded=0,first_changed=0,first_cycle=0,confirmed_seq=0;
    Ns hold_key=0,exit_key=0,policy_peak_interval=0,cycle_at=0;
    double actual_tilt=0,max_actual_tilt=0;
    Ns dry_timely=0,dry_total=0,dry_open=0;
    std::vector<std::array<Ns,7>> dry_events;
    Schedule first_monitor{};
    std::vector<std::array<Ns,12>> survey;
    Ns survey_count=0,survey_fit=0,survey_complete=0;
    Ns survey_baseline=0,survey_gap_events=0,survey_start=0,survey_end=0;
    Ns entry_rejects=0,entry_checked=0,entry_latest=0,entry_stale=0;
    double root_xy_peak=0,gyro_peak=0;
    std::vector<std::array<Ns,7>> eligibility;
    std::vector<std::array<Ns,13>> stream;
    Ns stream_start=0,stream_stop=0,stream_timely=0,stream_open=0,stream_supply_gap=0;
    Ns stream_sensor_gap=0,stream_inputs=0,stream_open_gap=0;
    std::vector<std::array<Ns,6>> forecast_events;
    Ns warm=0,slowest=0,qualified=0,takeoff=0,since=0,completed=0;
    Ns attempted=0,returned=0,ld=0,rd=0,damping=0,damping_attempts=0,late=0;
    Ns max_gap=0,max_elapsed=0,hand_attempts=0,phase=0,step=0;
    Ns skips_before=0,skips_after=0,seen_before=0,seen_after=0,prefetches=0;
    Ns last_timely_reply=0,gaps_at_admission=-1;
    Ns standby_count=0,standby_last=0,prompt_ns=0,key_ns=0;
    Ns first_seq=0,first_mapped=0,first_request=0,first_deadline=0,first_reply=0,first_ready=0;
    Ns first_written=0,last_request=0,last_reply=0,last_deadline=0;
    std::vector<std::array<Ns,6>> scheduling;
    bool unknown=false,grasp=false,frozen=false,shutdown=false;
    std::string reason="incomplete";
    void save(const Checks& g,const std::filesystem::path& dir,Bus& bus)const{
        std::ofstream out(dir/"owner.json");
        std::lock_guard l(bus.rx.mu);
        const auto& v=bus.rx.vio;
        auto table=[&](const char* name,const char* header,const auto& data){
            std::ofstream file(dir/name);
            file<<header<<'\n';
            for(const auto& row:data){
                for(size_t j=0;j<row.size();++j)file<<(j?",":"")<<row[j];
                file<<'\n';
            }
            file.close();check(bool(file),"timing_receipt");
        };
        const char* header="due,wake,decision,code,previous,seq,tick,mapped,arrival,ready,cpu";
        release.save(table);
        table("ingress.csv","seq,tick,source,mapped,arrival,ready,left,right,vio",bus.rx.ingress);
        table("slots.csv",header,pre.times);
        table("active-slots.csv",header,run.times);
        table("feedback-clock.csv",header,monitor.times);
        table("forecast.csv","seq,complete,source,produced,received,discarded",forecast_events);
        table("r2-arrivals.csv","seq,source,request,observed,deadline,timely,can_open",dry_events);
        table("r2-first.csv","seq,mapped,request,reply,checked,hand,pose,eligible,inspected,end,deadline,code",survey);
        table("r2-first-samples.csv",header,first_monitor.times);
        table("r2-entry.csv","seq,when,pose,gyro_microrad_s,velocity_um_s,check_stage,blocked",eligibility);
        table("s0-stream.csv","seq,source,request,received,engine_start,engine_end,sent,reply,left,right,vio,timely,nominal_fit",stream);
        table("thread-clock.csv","timestamp,thread_cpu,voluntary,involuntary,timer_cpu,rx_cpu",scheduling);
        table("standby-events.csv","at_ns,event,body_seq,gap_epoch,source_gap_epoch,valid_ns,remaining_ns",
              standby_events);
        std::ofstream timestamps(dir/"vio-clock.csv");
        timestamps<<"host_arrival,stamp,remote_wall,remote_monotonic,mapped,previous_mapped,age_lower_bound\n";
        for(const auto& row:v.audit){
            for(int j=0;j<7;j++)timestamps<<(j?",":"")<<row[j];
            timestamps<<'\n';
        }
        out<<std::boolalpha<<"{\"schema\":\"g0001-dds-owner/1\",\"reason\":\""<<reason
           <<"\",\"scheduled\":"<<pre.seen<<",\"new_feedback\":"<<pre.qualified
#ifdef NO_TX
           <<",\"rig_window_diagnostic\":false"
#else
           <<",\"rig_window_diagnostic\":true"
#endif
           <<",\"rig_admitted\":"<<(gaps_at_admission>=0)
           <<",\"within_2_5ms\":"<<pre.strict<<",\"missed\":"<<pre.seen-pre.qualified
           <<",\"observation_minimum\":"<<observed_minimum<<",\"observation_met\":"<<pre.observed()
           <<",\"all_400Hz_samples\":"<<(pre.seen==preflight_count && pre.qualified==pre.seen)
           <<",\"late\":"<<pre.late<<",\"stale\":"<<pre.stale<<",\"age_peak_ns\":"<<pre.mapped_max
           <<",\"wake_peak_ns\":"<<pre.max_wake<<",\"source_skips\":"<<bus.rx.skips
           <<",\"skips_before\":"<<skips_before<<",\"skips_in_window\":"<<skips_after-skips_before
           <<",\"first_seq_exclusive\":"<<seen_before<<",\"last_seq\":"<<seen_after
           <<",\"duplicates\":"<<bus.rx.duplicates<<",\"same_tick_updates\":"<<bus.rx.same_tick_updates
           <<",\"body_source_gap_max_ns\":"<<bus.rx.max_body_source_gap
           <<",\"body_arrival_gap_max_ns\":"<<bus.rx.max_body_arrival_gap
           <<",\"body_gaps\":"<<bus.rx.body_gaps.load()<<",\"body_gaps_at_admission\":"<<gaps_at_admission
           <<",\"body_source_gaps\":"<<bus.rx.body_source_gaps<<",\"body_gaps_at_key\":"<<gaps_at_key
           <<",\"standby_verify_only\":"<<verify_standby<<",\"first_prompt_ns\":"<<first_prompt_ns
           <<",\"standby_end_ns\":"<<standby_end_ns<<",\"standby_valid_ns\":"<<standby_valid_ns
           <<",\"standby_pauses\":"<<standby_pauses<<",\"standby_resumed\":"<<standby_resumed
           <<",\"standby_ignored_keys\":"<<standby_ignored
           <<",\"body_packets\":"<<bus.rx.previous
           <<",\"left_packets\":"<<bus.rx.hand_packets[0]<<",\"right_packets\":"<<bus.rx.hand_packets[1]
           <<",\"vio_accepted\":"<<v.count
           <<",\"vio_projection_rejects\":"<<v.discarded<<",\"vio_age_ns\":"<<v.last_age
           <<",\"vio_max_age_ns\":"<<v.max_age<<",\"vio_source_gap_ns\":"<<v.max_source_gap
           <<",\"vio_rx_gap_ns\":"<<v.max_receive_gap<<",\"active_slots\":"<<run.seen
           <<",\"active_fresh\":"<<run.qualified<<",\"active_strict\":"<<run.strict
           <<",\"release_clock\":\"g0001-rig-r2/1\",\"active_deferred\":"<<run.deferred
           <<",\"hold_attempts\":"<<keep_attempts<<",\"hold_returned\":"<<kept
           <<",\"late_policy_dropped\":"<<discarded<<",\"last_committed_seq\":"<<confirmed_seq
           <<",\"dry_r2_timely\":"<<dry_timely<<",\"dry_r2_total\":"<<dry_total
           <<",\"dry_r2_open\":"<<dry_open
           <<",\"r2_first_count\":"<<survey_count<<",\"r2_first_fit\":"<<survey_fit
           <<",\"r2_first_all_inputs\":"<<survey_complete
           <<",\"r2_prewarm_gaps\":"<<survey_baseline<<",\"r2_observed_gaps\":"<<survey_gap_events
           <<",\"r2_survey_start_ns\":"<<survey_start<<",\"r2_survey_end_ns\":"<<survey_end
           <<",\"stream_start_ns\":"<<stream_start<<",\"stream_end_ns\":"<<stream_stop
           <<",\"stream_queries\":"<<stream.size()<<",\"stream_timely\":"<<stream_timely
           <<",\"stream_open\":"<<stream_open<<",\"stream_supply_gap_ns\":"<<stream_supply_gap
           <<",\"stream_open_gap_ns\":"<<stream_open_gap<<",\"stream_inputs\":"<<stream_inputs
           <<",\"stream_sensor_gap_ns\":"<<stream_sensor_gap
           <<",\"r2_entry_checks\":"<<entry_checked<<",\"r2_entry_rejections\":"<<entry_rejects
           <<",\"r2_stale_events\":"<<release.invalid_events<<",\"r2_stale_mask\":"<<release.invalid_mask
           <<",\"r2_trace_lost\":"<<release.lost<<",\"r2_first_fault_ns\":"<<release.first_fault_ns
           <<",\"r2_first_failed_batch\":"<<release.fail_batch<<",\"r2_first_failed_index\":"<<release.fail_row
           <<",\"r2_first_failed_limit\":"<<release.fail_limit<<",\"r2_first_failed_at\":"<<release.fail_time
           <<",\"r2_entry_last_blocked\":"<<entry_latest<<",\"r2_entry_stale\":"<<entry_stale
           <<",\"r2_peak_xy_mps\":"<<root_xy_peak<<",\"r2_peak_gyro_rad_s\":"<<gyro_peak
           <<",\"first_changed_ns\":"<<first_changed<<",\"first_cycle_ns\":"<<first_cycle
           <<",\"last_cycle_ns\":"<<cycle_at<<",\"policy_gap_max_ns\":"<<policy_peak_interval
           <<",\"key_H_ns\":"<<hold_key<<",\"key_X_ns\":"<<exit_key
           <<",\"last_measured_torso_deg\":"<<actual_tilt<<",\"peak_measured_torso_deg\":"<<max_actual_tilt
           <<",\"last_write_return_ns\":"<<last_written<<",\"write_gap_max_ns\":"<<write_spacing_max
           <<",\"write_gap_min_ns\":"<<(write_spacing_min==INT64_MAX?0:write_spacing_min)
           <<",\"monitor_observations\":"<<monitor.seen<<",\"monitor_fresh\":"<<monitor.qualified
           <<",\"monitor_deferred\":"<<monitor.deferred<<",\"monitor_strict\":"<<monitor.strict
           <<",\"monitor_max_age_ns\":"<<monitor.mapped_max<<",\"monitor_gap_max_ns\":"<<monitor.max_separation
           <<",\"monitor_first_ns\":"<<monitor.first_used<<",\"monitor_last_ns\":"<<monitor.used
           <<",\"active_slot_rows\":"<<run.times.size()<<",\"ingress_rows\":"<<bus.rx.ingress.size()
           <<",\"active_slots_truncated\":"<<(run.times.size()!=size_t(run.seen))
           <<",\"ingress_truncated\":"<<(bus.rx.ingress.size()<size_t(bus.rx.previous+bus.rx.duplicates))
           <<",\"vio_clock_truncated\":"<<(v.audit.size()<size_t(v.count+v.discarded+v.repeats))
           <<",\"warmup\":"<<warm<<",\"cold_peak_ns\":"<<slowest<<",\"warmup_valid\":"<<qualified
           <<",\"last_timely_reply_ns\":"<<last_timely_reply
           <<",\"standby_count\":"<<standby_count<<",\"last_standby_ns\":"<<standby_last
           <<",\"prompt_only\":"<<prompt_only<<",\"body_matches_at_prompt\":"<<body_matches
           <<",\"prompt_ns\":"<<prompt_ns<<",\"key_S_ns\":"<<key_ns
           <<",\"operator_S_ns\":"<<takeoff<<",\"cycles_complete\":"<<completed
           <<",\"first_seq\":"<<first_seq<<",\"first_mapped_ns\":"<<first_mapped
           <<",\"first_request_ns\":"<<first_request<<",\"first_deadline_ns\":"<<first_deadline
           <<",\"first_reply_ns\":"<<first_reply<<",\"first_ready_ns\":"<<first_ready
           <<",\"first_write_return_ns\":"<<first_written<<",\"last_request_ns\":"<<last_request
           <<",\"last_reply_ns\":"<<last_reply<<",\"last_deadline_ns\":"<<last_deadline
           <<",\"prefetches\":"<<prefetches
           <<",\"body_attempts\":"<<attempted<<",\"body_returned\":"<<returned
           <<",\"left_returned\":"<<ld<<",\"right_returned\":"<<rd<<",\"finger_attempts\":"<<hand_attempts
           <<",\"damping_attempts\":"<<damping_attempts<<",\"damping_returned\":"<<damping
           <<",\"submission_gap_max_ns\":"<<max_gap<<",\"policy_response_max_ns\":"<<max_elapsed
           <<",\"unknown\":"<<unknown<<",\"operator_X\":"<<shutdown<<",\"operator_H\":"<<frozen
           <<",\"grip_authorized\":"<<grasp<<",\"phase\":"<<phase<<",\"step\":"<<step
           <<",\"peak_step_rad\":"<<g.peak_step<<",\"peak_tilt_deg\":"<<g.peak_tilt*180./M_PI
           <<",\"peak_effort_fraction\":"<<g.peak_effort<<",\"peak_ankle_drift_m\":"<<g.peak_drift
           <<",\"physical_acceptance\":null,\"dds_return_is_motor_feedback\":false}\n";
        out.close();check(bool(out),"receipt_write");
    }
};
struct Readiness{
    Bus& bus;
    Checks& guard;
    Link& link;
    Metrics& stats;
    void boot(){
        hardware();
        const auto deadline=now()+12*1000*ms;
        for(;;){
            bus.ownership();
            auto f=bus.rx.get();
            if(f.good(now()) && now()-f.mapped<slot)break;
            check(!quitting && now()<deadline,"sensor_alignment_timeout");
            std::this_thread::sleep_for(1ms);
        }
        bus.links();
        bus.latched=true;
    }
#ifndef NO_TX
    // The foreground entry has already collected the full mode, command and
    // four-stream window. Connect the actual owner, validate a current S0
    // response and hand off to the operator. Diagnostic sweeps stay in NO_TX.
    void prepare_s0(){
        boot();
        timer_setup(true);
        const auto end=now()+12*1000*ms;
        Ns next=0,previous=0;
        stats.dry_events.reserve(64);
        std::cout<<"正在连接 Metatron S0。只预热，未发运动指令。"<<std::endl;
        for(;;){
            check(!quitting && link.alive() && tcgetpgrp(0)==getpgrp(),"operator_or_policy_lost");
            check(now()<end,"no_recent_timely_policy_reply");
            bus.ownership();
            auto basis=bus.rx.get();
            const auto t=now();
            if(t<next || basis.seq<=previous || !basis.good(t,reserve) || t+reserve-basis.mapped>=slot){
                link.wait_for_reply(end,false);
                continue;
            }
            guard.observe(basis,false);
            basis.flags=DRY;
            previous=basis.seq;
            const Ns start=now();
            next=start+period;
            link.post(&basis,frame_bytes);
            Batch discarded{};
            while(!link.read(discarded)){
                check(!quitting && now()-start<warmup_timeout && now()<end,"warmup_timeout");
                bus.ownership();
                check(bus.rx.get().good(now()),"feedback_during_warmup");
                link.wait_for_reply(std::min(end,start+warmup_timeout),false);
            }
            const Ns reply=now();
            guard.verify(discarded,basis,nullptr,false,nullptr,false);
            const bool timely=R2Clock::timely(basis,reply);
            const bool fits=R2Clock::can_open(basis,reply);
            ++stats.warm;++stats.dry_total;
            stats.slowest=std::max(stats.slowest,reply-start);
            stats.dry_timely+=timely;stats.dry_open+=fits;
            stats.dry_events.push_back({basis.seq,basis.mapped,start,reply,basis.mapped+period,timely,fits});
            if(!timely)continue;
            ++stats.qualified;
            stats.last_timely_reply=reply;
            bus.links();bus.ownership();hardware();
            const auto state=bus.rx.get();
            check(state.good(now()) && state.mode==basis.mode,"feedback_at_admission");
            guard.observe(state,true);
            check(!quitting && link.alive() && now()-reply<warmup_timeout,"no_recent_timely_policy_reply");
            stats.gaps_at_admission=state.gap_epoch;
            stats.admission_state=state;
            return;
        }
    }
#endif
    void verify(bool evented=false){
        boot();
        timer_setup();
        Sample basis{};
        Ns begin=0;
        bool pending=false;
        Batch draft{};
        stats.dry_events.reserve(preflight_count/8);
        auto accept_warmup=[&]{
            const auto t=now();
            ++stats.warm;
            ++stats.dry_total;
            const bool timely=R2Clock::timely(basis,t),fits=R2Clock::can_open(basis,t);
            stats.dry_timely+=timely;
            stats.dry_open+=fits;
            stats.dry_events.push_back({basis.seq,basis.mapped,begin,t,basis.mapped+period,timely,fits});
            stats.slowest=std::max(stats.slowest,t-begin);
            guard.verify(draft,basis,nullptr,false,nullptr,false);
            if(t-basis.mapped<period && basis.good(basis.ready) &&
               t-std::min(basis.hand[0],basis.hand[1])<hand_limit && t-basis.pose<pose_limit){
                ++stats.qualified;
                stats.last_timely_reply=t;
            }
            pending=false;
        };
        std::cout<<"正在原生宿主采集 6 秒。无输出，联查本体、双手、VIO、外部发令和本机策略。"<<std::endl;
        {
            std::lock_guard l(bus.rx.mu);
            stats.skips_before=bus.rx.skips;stats.seen_before=bus.rx.previous;
        }
        // Only the timer thread may consume the 400 Hz schedule. DDS
        // discovery, ownership surveillance, FK checks and policy IPC run
        // on the supervising thread. No sample is produced by extrapolation.
        std::vector<Sample> observations(preflight_count);
        stats.scheduling.resize(preflight_count);
        // A parallel receiver on the same real streams measures the release
        // clock with no writer, dummy ACK, history advance or motor payload.
        // Keep the independent fixed 2.5 ms benchmark unchanged.
        std::exception_ptr monitor_error;
        std::atomic<Ns> window_start{0};
        std::jthread monitor([&](std::stop_token stop){
            try{
                timer_setup();
                CpuScope observer({8,9});
                while(!window_start.load(std::memory_order_acquire)){
                    if(stop.stop_requested()||quitting)return;
                    std::this_thread::sleep_for(100us);
                }
                Ns due=window_start.load();
                const Ns end=due+preflight_count*slot;
                while(due<end && !stop.stop_requested() && !quitting){
                    auto state=stats.monitor.take(bus,due,true,true);
                    // Real decision times, not backfilled nominal timestamps.
                    due=(state.seq?stats.monitor.used:now())+slot;
                }
            }catch(...){monitor_error=std::current_exception();}
        });
        std::atomic<int> published{0};
        std::exception_ptr sampling_error;
        std::jthread sampler([&](std::stop_token cancel){
            try{
                timer_setup(true);
                const auto first=now()+ms;
                window_start.store(first,std::memory_order_release);
                for(int j=0;j<preflight_count && !cancel.stop_requested();j++){
                    check(!quitting,"cancelled");
                    observations[j]=stats.pre.take(bus,first+j*slot,true);
                    timespec work{};rusage ru{};
                    clock_gettime(CLOCK_THREAD_CPUTIME_ID,&work);
                    getrusage(RUSAGE_THREAD,&ru);
                    stats.scheduling[j]={now(),Ns(work.tv_sec)*1000000000+work.tv_nsec,ru.ru_nvcsw,
                        ru.ru_nivcsw,sched_getcpu(),bus.rx.body_cpu.load(std::memory_order_relaxed)};
                    published.store(j+1,std::memory_order_release);
                    published.notify_one();
                }
            }catch(...){
                sampling_error=std::current_exception();
                published.store(-1,std::memory_order_release);
                published.notify_one();
            }
        });
        for(int i=0;i<preflight_count;i++){
            check(!quitting,"cancelled");
            for(;;){
                int n=published.load(std::memory_order_acquire);
                if(n<0)std::rethrow_exception(sampling_error);
                if(n>i)break;
                if(evented && pending){
                    if(link.read(draft))accept_warmup();
                    else{
                        check(now()-begin<warmup_timeout,"warmup_timeout");
                        link.wait_for_reply(begin+warmup_timeout,false);
                    }
                }else published.wait(n,std::memory_order_acquire);
            }
            const auto& f=observations[i];
            bus.ownership();
            if(i%40==0){hardware();bus.links();}
            if(pending && link.read(draft))accept_warmup();
            check(!pending || now()-begin<warmup_timeout,"warmup_timeout");
            if(f.seq){
                guard.observe(f,false);
                if(!pending && i%8==0 && i<preflight_count-16 && f.good(now(),reserve) &&
                   now()+reserve-f.mapped<slot){
                    basis=f;basis.flags=DRY;
                    begin=now();link.post(&basis,frame_bytes);pending=true;
                }
            }
        }
        sampler.join();
        monitor.join();
        if(monitor_error)std::rethrow_exception(monitor_error);
        std::cout<<"反馈驱动只读计时 "<<stats.monitor.qualified<<"/"<<stats.monitor.seen
                 <<"，晚于原网格 "<<stats.monitor.deferred<<"，最大采样年龄 "
                 <<stats.monitor.mapped_max/1e6<<" ms。无写入、无历史提交。"<<std::endl;
        timer_setup(true);
        {
            std::lock_guard l(bus.rx.mu);
            stats.skips_after=bus.rx.skips;stats.seen_after=bus.rx.previous;
        }
        if(pending){
            while(now()-begin<warmup_timeout && !quitting){
                if(link.read(draft)){
                    accept_warmup();break;
                }
                std::this_thread::sleep_for(200us);
            }
            check(!pending,"warmup_reply_missing");
        }
        std::cout<<"实际按槽获得新反馈 "<<stats.pre.qualified<<"/"<<stats.pre.seen
                 <<"，含 0.5 ms 余量且年龄低于 2.5 ms "<<stats.pre.strict
                 <<"，调度迟到 "<<stats.pre.late<<"，无推进样本 "<<stats.pre.stale
                 <<"，时限内冷首提案 "<<stats.qualified<<"/"<<stats.warm<<std::endl;
        std::cout<<"R2 只读策略回包 "<<stats.dry_timely<<"/"<<stats.dry_total
                 <<" 仍在原始有效期内，含原生延迟余量 "<<stats.dry_open
                 <<"。本组没有写入与策略提交。"<<std::endl;
    }
#ifdef NO_TX
    void view(const std::filesystem::path& out){
        boot();
        bus.ownership();bus.links();hardware();
        auto start=bus.rx.get();
        check(start.good(now()),"before_view_state");
        guard.observe(start,true);
        start.flags=TAKE_VIEW;
        const Ns earliest=now();
        link.post(&start,frame_bytes);
        std::array<Ns,4> stamp{};
        int i=0;
        while(true){
            check(!quitting && now()-earliest<20*1000*ms && link.alive(),"camera_session_lost");
            const auto count=recv(link.fd,&stamp,sizeof(stamp),MSG_DONTWAIT|MSG_TRUNC);
            check(count<0?(errno==EAGAIN || errno==EINTR):count==sizeof(stamp),"camera_header_missing");
            bus.ownership();
            if((++i)%50==0){bus.links();hardware();}
            const auto current=bus.rx.get();
            check(current.good(now()) && current.mode==start.mode,"state_during_capture");
            guard.observe(current,true);
            if(count==sizeof(stamp))break;
            std::this_thread::sleep_for(1ms);
        }
        auto [paired,t]=bus.rx.exposure(stamp,earliest,now());
        guard.observe(paired,true);
        for(int j=0;j<29;++j)check(std::abs(paired.q[j]-start.q[j])<.09,"moved_during_capture");
        bus.ownership();bus.links();
        std::ofstream sensor(out/"exposure.bin",std::ios::binary);
        sensor.write((const char*)&paired,frame_bytes);
        sensor.close();
        check(bool(sensor),"exposure_record");
        paired.flags=TAKE_VIEW;
        link.post(&paired,frame_bytes);
        link.post(t);
    }
#endif
    void admission(bool r2=false){
        bus.links();bus.ownership();hardware();
#ifdef NO_TX
        // Keep the historical benchmark for explicitly requested listener runs.
        if(!r2){
            check(stats.pre.observed(),"insufficient_observation_window");
            check(stats.warm>=275 && stats.qualified==stats.warm,"inference_response_late");
            std::lock_guard l(bus.rx.mu);
            check(!bus.rx.skips,"body_tick_gap_unresolved");
            return;
        }
#else
        (void)r2;
#endif
        // Rig only. Counts are evidence, not deadlines for future control.
        // Require current live inputs and a recent, timely, validated dry reply.
        // Never carry a dry proposal into the first active submission.
        check(!quitting && stats.pre.seen==preflight_count,"preflight_incomplete");
        check(link.alive() && stats.last_timely_reply && now()-stats.last_timely_reply<warmup_timeout,
              "no_recent_timely_policy_reply");
        const Ns baseline=bus.rx.body_gaps.load();
        const auto f=bus.rx.get();
#ifndef NO_TX
        check(f.good(now()),"feedback_at_admission");
        guard.observe(f,true);
        stats.gaps_at_admission=baseline;
        std::cout<<"吊架模式的 6 秒反馈计数、预热达标率和 tick 跳号仅作诊断。"
                    "正在核对实时反馈和控制权，尚未发令。"<<std::endl;
#else
        stats.survey_baseline=baseline;
        stats.eligibility.reserve(1024);
        const Ns admission_time=now();
        if(!f.good(admission_time)){++stats.entry_stale;stats.release.bad(f,admission_time,0);}
        else probe_entry(f,0);
#endif
    }
#ifdef NO_TX
    // Continuous supply observation. No command packet, virtual return,
    // inferred execution or history step. Health clocks run independently.
    void stream_s0(){
        boot();
        timer_setup(true);
        stream_reserve();
        R2Clock clock;
        auto anchor=bus.rx.get();
        check(anchor.good(now()),"no_stream_anchor");
        const Ns base=bus.rx.body_gaps.load();
        stats.survey_baseline=base;
        probe_entry(anchor,0);
        std::cout<<"连续观察同一个 S0 实例，固定初始参考，按实时状态推理。无运动写端或历史提交。"<<std::endl;
        Ns start=stats.stream_start=now(),end=start+12*1000*ms;
        Ns last_ready=start,last_fit=start,last_state=start,inspect_at=start,request=0,seq=0;
        Sample basis{};
        bool pending=false;
        clock.start(start);
        for(;;){
            check(!quitting && link.alive(),"stream_lost");
            if(now()>=inspect_at){
                bus.ownership();bus.links();hardware();
                inspect_at=now()+100*ms;
            }
            std::array<Ns,5> reply{};
            if(pending){
                const auto bytes=recv(link.fd,reply.data(),sizeof(reply),MSG_DONTWAIT|MSG_TRUNC);
                const Ns t=now();
                if(bytes<0){
                    check(errno==EINTR || errno==EAGAIN,"stream_read_error");
                    check(t-request<warmup_timeout,"stream_reply_timeout");
                }else{
                    check(bytes==sizeof(reply) && reply[0]==basis.seq && request<=reply[1] &&
                          reply[1]<=reply[2] && reply[2]<=reply[3] && reply[3]<=reply[4] && reply[4]<=t,
                          "stream_reply_order");
                    const bool timely=R2Clock::timely(basis,t);
                    clock.response_seen(t);
                    const bool fits=stats.release.budget(basis,7,t,t,request,t).ok();
                    stats.stream.push_back({basis.seq,basis.mapped,request,reply[1],reply[2],reply[3],
                              reply[4],t,basis.hand[0],basis.hand[1],basis.pose,timely,fits});
                    if(timely){
                        ++stats.stream_timely;
                        stats.stream_supply_gap=std::max(stats.stream_supply_gap,t-last_ready);
                        last_ready=t;
                    }
                    if(fits){
                        ++stats.stream_open;
                        stats.stream_open_gap=std::max(stats.stream_open_gap,t-last_fit);
                        last_fit=t;
                    }else{
                        // Match the R2 forecast loop: ask for the next new
                        // observation immediately instead of idling until the
                        // next 50 Hz beat. Never mark a prediction accepted.
                        clock.request_new_input(t);
                    }
                    pending=false;
                }
            }
            auto sample=bus.rx.get();
            const Ns t=now();
            check(sample.mode==anchor.mode,"stream_mode_changed");
            if(sample.seq>seq){
                seq=sample.seq;
                if(sample.good(t)){
                    guard.observe(sample,false);
                    ++stats.stream_inputs;
                    stats.stream_sensor_gap=std::max(stats.stream_sensor_gap,t-last_state);
                    last_state=t;
                }else stats.release.bad(sample,t,1);
            }
            if(t>=end && !pending)break;
            if(!pending && t<end && t>=clock.next_sample && sample.seq>clock.request_seq &&
               (!clock.request_seq || sample.tick!=basis.tick) &&
               sample.good(t,reserve) && t+reserve-sample.mapped<slot &&
               clock.next_pair(sample,t,clock.next_sample)){
                basis=sample;
                basis.flags=16384;
                request=now();
                if(request+reserve-basis.mapped>=slot)continue;
                clock.request(basis,request);
                link.post(&basis,frame_bytes);
                pending=true;
            }
            bus.ownership();
            link.wait_for_reply(t+250000,false);
        }
        const auto f=bus.rx.get();
        const Ns finish=stats.stream_stop=now();
        stats.stream_supply_gap=std::max(stats.stream_supply_gap,finish-last_ready);
        stats.stream_open_gap=std::max(stats.stream_open_gap,finish-last_fit);
        stats.stream_sensor_gap=std::max(stats.stream_sensor_gap,finish-last_state);
        stats.survey_gap_events=bus.rx.body_gaps.load()-base;
        bus.links();hardware();bus.ownership();
        std::cout<<"连续 S0 推理 "<<stats.stream.size()<<" 次，20 ms 内 "<<stats.stream_timely
                 <<" 次，及时结果最大间隔 "<<stats.stream_supply_gap/1e6
                 <<" ms。具备名义八步余量 "<<stats.stream_open<<" 次，最大间隔 "
                 <<stats.stream_open_gap/1e6<<" ms。无输出。"<<std::endl;
        check(f.good(now()) && probe_entry(f,3),"stream_exit_state");
        check(!stats.survey_gap_events && stats.stream_sensor_gap<period,"stream_feedback_gap");
        check(stats.stream_timely && stats.stream_supply_gap<3*period,"stream_policy_supply_gap");
        check(stats.stream_open && stats.stream_open_gap<3*period,"stream_open_supply_gap");
    }
    void stream_reserve(){
        stats.stream.reserve(640);
        stats.eligibility.reserve(8);
    }

    // Never clear a protection event. For a listener a rejected opportunity
    // does not require disconnecting from the rest of the observation window.
    bool probe_entry(const Sample& f,Ns stage){
        const double gyro=std::hypot(f.imu[4],f.imu[5],f.imu[6]);
        const double speed=std::hypot(f.velocity[0],f.velocity[1]);
        stats.root_xy_peak=std::max(stats.root_xy_peak,speed);
        stats.gyro_peak=std::max(stats.gyro_peak,gyro);
        Ns reason=0;
        try{guard.observe(f,true);}
        catch(const std::runtime_error& e){
            if(std::string_view(e.what())=="moving_root")reason=1;
            else if(std::string_view(e.what())=="moving_at_handoff")reason=2;
            else throw;
        }
        stats.eligibility.push_back({f.seq,now(),f.pose,Ns(gyro*1.e6),Ns(speed*1.e6),stage,reason});
        ++stats.entry_checked;
        if(reason){++stats.entry_rejects;stats.release.note_fault(now());}
        stats.entry_latest=reason;
        return !reason;
    }
    // Independent first proposals from real sensors only. There is no S,
    // call to write(), simulated plant, ACK, operator grant or history here.
    void survey_first(){
        const Ns start=now(),end=start+handover_valid;
        stats.survey_start=start;
        const Ns mode=bus.rx.get().mode;
        Ns previous=stats.seen_after,inspection=0;
        auto monitor=[&]{
            check(!quitting && link.alive(),"r2_probe_interrupted");
            bus.ownership();
            if(now()>=inspection){bus.links();hardware();inspection=now()+100*ms;}
            auto state=bus.rx.get();
            check(state.mode==mode,"r2_mode_changed");
            const Ns observed=now();
            if(!state.good(observed)){
                ++stats.entry_stale;
                stats.release.bad(state,observed,1);
            }
            return state;
        };
        stats.survey.reserve(256);
        std::cout<<"R2 只读首拍检查。使用真实新反馈，不发令，也不推进执行历史。"<<std::endl;
        for(Ns next=start;next<end;){
            if(now()>=end)break;
            auto basis=monitor();
            const Ns t=now();
            if(t<next || basis.seq<=previous || !basis.good(t,reserve) || t+reserve-basis.mapped>=slot ||
               !R2Clock::prefer_pair(basis,t,next)){
                link.wait_for_reply(end,false);
                continue;
            }
            if(!probe_entry(basis,1)){next=t+period;previous=basis.seq;continue;}
            basis.flags=SURVEY;
            const Ns request=now();
            if(request+reserve-basis.mapped>=slot)continue;
            next=request+period;
            previous=basis.seq;
            link.post(&basis,frame_bytes);
            Batch proposed{};
            while(!link.read(proposed)){
                monitor();
                check(now()-request<warmup_timeout,"r2_probe_policy_timeout");
                link.wait_for_reply(request+warmup_timeout,false);
            }
            const Ns reply=now();
            guard.verify(proposed,basis,nullptr,false,nullptr,false);
            const Ns checked=now();
            const Ns hand=std::min(basis.hand[0],basis.hand[1]);
            const Ns deadline=basis.mapped+period;
            const auto budget=stats.release.budget(basis,1,checked,checked,request,reply);
            const bool eligible=budget.ok();
            ++stats.survey_count;
            stats.survey_fit+=eligible;
            Ns inspected=0,code=eligible?0:(checked+2*slot+reserve>=deadline?1:2);
            // Inspect the original deadlines across eight future occasions.
            // No write is assumed to have succeeded. Real writes cost extra
            // time, so even a full set of observations is only a necessary test.
            Ns earliest=checked;
            for(int i=0;eligible && i<8;++i){
                Ns stop=std::min(hand+hand_limit,basis.pose+pose_limit);
                if(i==2)stop=std::min(stop,deadline);
                auto state=stats.first_monitor.take(bus,earliest,true,true,stop);
                auto record=[&](Ns finish,Ns result){
                    auto& m=stats.first_monitor;
                    stats.release.step(basis,state.seq?state:m.missed_input,i,earliest,
                                       m.wake_ns,m.decision_ns,finish,result,0,checked);
                };
                if(!state.seq){code=3;record(now(),code);break;}
                monitor();
                if(i==0){
                    if(!probe_entry(state,2)){code=5;record(now(),code);break;}
                }else guard.observe(state,false);
                if(i==0)for(int j=0;j<29;++j)
                    check(std::abs(state.q[j]-basis.q[j])<.09,"r2_posture_changed");
                guard.effort(proposed.sample[i],state);
                const Ns finish=now();
                if(i==0 && !stats.release.budget(basis,2,finish,earliest,request,reply).ok()){
                    code=6;record(finish,code);break;
                }
                if(finish>=stop || finish>=rig_cutoff(earliest,state) || !state.good(finish)){
                    code=4;record(finish,code);break;
                }
                record(finish,0);
                ++inspected;
                earliest=finish+slot;
            }
            if(inspected==8)++stats.survey_complete;
            stats.survey.push_back({basis.seq,basis.mapped,request,reply,checked,hand,basis.pose,
                                    eligible,inspected,now(),deadline,code});
        }
        const auto current=monitor();
        if(current.good(now()))probe_entry(current,3);
        stats.survey_end=now();
        stats.survey_gap_events=bus.rx.body_gaps.load()-stats.survey_baseline;
        std::cout<<"独立首拍取样 "<<stats.survey_count<<"，预算可用 "<<stats.survey_fit
                 <<"，八次只读检查均在有效期内 "<<stats.survey_complete
                 <<"。没有执行拍或写端回执。"<<std::endl;
        std::cout<<"预热期本体间隔超限 "<<stats.survey_baseline<<" 次，首拍观察期间 "
                 <<stats.survey_gap_events<<" 次，姿态不满足接管条件 "<<stats.entry_rejects
                 <<"/"<<stats.entry_checked<<"。异常保留在回执中。"<<std::endl;
        check(stats.survey_count && stats.survey_fit,"r2_no_timely_first_proposal");
        check(!stats.survey_gap_events,"r2_body_gap_during_survey");
        check(!stats.entry_stale,"r2_input_invalid");
        check(!stats.entry_rejects,"r2_entry_movement_observed");
        check(stats.survey_complete==stats.survey_fit,"r2_open_window_shortfall");
        check(!stats.survey_baseline,"r2_observed_body_gap");
        check(stats.monitor.qualified==stats.monitor.seen && stats.monitor.seen,"r2_feedback_deadline");
    }
#endif
};


#ifndef NO_TX
struct Keys {
    termios saved{};
    Keys(){
        check(isatty(0)&&isatty(1)&&tcgetpgrp(0)==getpgrp()&&!tcgetattr(0,&saved),"foreground_required");
        auto t=saved;
        t.c_lflag&=~(ICANON|ECHO);t.c_iflag&=~IXON;t.c_cc[VTIME]=0;t.c_cc[VMIN]=0;
        check(!tcsetattr(0,TCSANOW,&t),"terminal_setup");
    }
    ~Keys(){tcsetattr(0,TCSAFLUSH,&saved);}
    char read(){
        check(!quitting && tcgetpgrp(0)==getpgrp(),"operator_lost_or_signal");
        unsigned char buf[128];
        auto n=::read(0,buf,sizeof buf);
        check(n>=0,"terminal_lost");
        for(int j=0;j<n;j++)if(std::tolower(buf[j])=='x')return 'x';
        for(int j=0;j<n;j++)if(std::tolower(buf[j])=='h')return 'h';
        return n==1?std::tolower(buf[0]):0;
    }
    void clear(){
        auto key=read();
        check(key!='x' && key!='h' && !tcflush(0,TCIFLUSH),"operator_cancelled");
    }
};
template<class Msg> struct Output {
    Watch<Msg>& watch;
    dds::pub::DataWriter<Msg> writer;
    Output(Watch<Msg>& w,dds::pub::Publisher& pub):watch(w),
        writer(pub,w.topic,pub.default_datawriter_qos()
        << Reliability::Reliable(dds::core::Duration::from_millisecs(1))<<History::KeepLast(1)){
        check(!watch.own,"duplicate_owner");
        watch.own=writer.instance_handle();
    }
    bool linked(){return writer.publication_matched_status().current_count()>=2;}
};
#include "grip_output.hpp"
struct Trace {
    Ns kind=0,cycle=0,index=0,phase=0,step=0,policy_seq=0,sensor_seq=0,tick=0,ready=0,source=0;
    Ns left=0,right=0,pose=0,due=0,begin=0,end=0,ok=0;
    Row q{},dq{},tau{};
    std::array<float,87> cmd{};
    Hands fingers{};
};
static_assert(sizeof(Trace)==1280 && offsetof(Trace,cmd)==832 && offsetof(Trace,fingers)==1184);
struct Transport {
    std::ofstream trace,requests,damping;
    std::filesystem::path permission;
    Bus& bus;
    Checks& guard;
    Metrics& stats;
    Link& link;
    Keys keys;
    dds::pub::Publisher pub;
    Output<Low> body;
    // Only a separately commissioned aligned site can install a hand lane.
    // The rig entry leaves it absent for the entire lifetime of this owner.
    std::unique_ptr<RevoPair> revo;
    int mode=-1;
    R2Clock cadence;
    Ns& sent=cadence.last_sent;
    Ns batch_due=0,forecast_start=0;
    Ack ack{};
    Position drive{};
    bool awaiting_reply=false;
    const bool prompt_only;
    Transport(Bus& b,Checks& g,Metrics& m,Link& l,const std::filesystem::path& dir):
        trace(dir/"submissions.bin",std::ios::binary),requests(dir/"proposals.bin",std::ios::binary),
        damping(dir/"damping.bin",std::ios::binary),permission(dir/"permission.json"),
        bus(b),guard(g),stats(m),link(l),pub(b.dp),body(b.body,pub),prompt_only(m.prompt_only) {
        check(trace && requests && damping,"trace_open");
    }
    void save(Trace& row){
        trace.write(reinterpret_cast<const char*>(&row),sizeof(row));
        check(bool(trace),"trace_failure");
    }
    void controls(){
        const auto key=keys.read();
        if(key=='x'){stats.shutdown=true;stats.exit_key=now();throw std::runtime_error("operator_exit");}
        if(key=='h'&&!stats.frozen){
            stats.frozen=true;
            stats.hold_key=now();
            std::cout<<"H 已锁定。完成已提交策略拍后只调用原生保持，不能恢复任务。"<<std::endl;
        }
    }
    Sample wait_permission(){
        Ns deadline=now()+4*1000*ms;
        // Writer discovery alone has no motor payload. Wait for our own watcher and
        // a distinct subscriber before freezing the complete writer inventory.
        while(!body.linked() || bus.body.reader.subscription_matched_status().current_count()<
              bus.body.registered+1){
            check(!quitting && now()<deadline,"body_consumer_unavailable");
            std::this_thread::sleep_for(5ms);
        }
        bus.ownership();bus.links();
        // Keep the original handover posture even if local reception stalls.
        const Sample anchor=stats.admission_state;
        check(anchor.seq && anchor.gap_epoch==stats.gaps_at_admission,"standby_anchor");
        mode=int(anchor.mode);
        keys.clear();
        stats.standby_events.reserve(128);
        Ns next=0,last_dry=0,seen=anchor.gap_epoch;
        Ns active_since=0,last_checked=0,paused_at=0,refresh_after=0;
        Ns end=now()+warmup_timeout,outer=end+2*handover_valid;
        auto event=[&](Ns t,Ns code,const Sample& f){
            stats.standby_events.push_back({t,code,f.seq,f.gap_epoch,f.source_gap_epoch,
                                            stats.standby_valid_ns,handover_valid-stats.standby_valid_ns});
        };
        auto pause=[&](Ns t,const Sample& f){
            check(!stats.key_ns && !stats.takeoff && !stats.attempted && !awaiting_reply,
                  "feedback_after_S");
            if(!paused_at){
                if(active_since){
                    stats.standby_valid_ns+=std::clamp<Ns>(last_checked-active_since,0,
                                                        handover_valid-stats.standby_valid_ns);
                    active_since=0;
                    std::cout<<"本体接收暂缓，S 暂时无效。请等重新提示，X 可取消。"<<std::endl;
                }
                ++stats.standby_pauses;
                paused_at=t;
                event(t,2,f);
            }
            refresh_after=t;
            seen=f.gap_epoch;
        };
        auto read_key=[&]{
            const auto key=keys.read();
            check(key!='x' && key!='h',"operator_cancelled");
            if(key=='s' && (!active_since || prompt_only)){
                ++stats.standby_ignored;
                return char(0);
            }
            return key;
        };
        // Continue using the uncommitted diagnostic lane during the prompt.
        // Drain each reply before reading S. A warm reply can never be the
        // first live batch, even if S arrives in the middle of inference.
        auto current=[&]{
            bus.ownership();
            auto f=bus.rx.get();
            check(!quitting && tcgetpgrp(0)==getpgrp(),"operator_lost_or_signal");
            check(f.mode==mode && body.linked() && link.alive(),"feedback_before_S");
            const Ns t=now();
            check(t<outer && (!paused_at || t-paused_at<warmup_timeout),"standby_feedback_timeout");
            check(f.source_gap_epoch==anchor.source_gap_epoch,"body_source_gap_before_S");
            const Ns invalid=f.invalid(t);
            check(!(invalid&~Ns(4)),"feedback_before_S");
            if(invalid || f.gap_epoch!=seen || bus.rx.body_gaps.load()!=f.gap_epoch){
                pause(t,f);
                return Sample{};
            }
            if(paused_at && (f.mapped<=refresh_after || f.pose<=refresh_after ||
                            std::min(f.hand[0],f.hand[1])<=refresh_after))return Sample{};
            if(active_since)last_checked=std::min(end,t);
            return f;
        };
        for(;;){
            auto f=current();
            const auto key=read_key();
            const Ns key_time=now();
            if(active_since && key_time>=end){
                stats.standby_valid_ns=handover_valid;
                stats.standby_end_ns=key_time;
                event(key_time,4,f);
                if(stats.verify_standby)return {};
                throw std::runtime_error("takeover_permission_expired");
            }
            if(!f.seq){
                link.wait_for_reply(outer,true);
                continue;
            }
            if(!prompt_only && active_since && key=='s'){
                // A key racing an input gap must never be queued for later.
                if(bus.rx.body_gaps.load()!=seen || !f.good(key_time)){
                    ++stats.standby_ignored;
                    pause(key_time,f);
                    continue;
                }
                stats.key_ns=key_time;
                stats.gaps_at_key=seen;
                stats.standby_valid_ns+=key_time-active_since;
                stats.standby_end_ns=key_time;
                event(key_time,5,f);
                guard.observe(f,true);
                for(int j=0;j<29;j++)check(std::abs(anchor.q[j]-f.q[j])<.09,"posture_changed");
                hardware();bus.links();bus.ownership();
                // The operator confirms the field conditions AND requests this
                // specific handover with one foreground key. No automatic arm.
                std::ofstream proof(permission);
                proof<<"{\"scope\":\"rig_body_only\",\"mode\":\"operator_confirmed_full_rig\","
                        "\"key\":\"S\",\"at_ns\":"<<stats.key_ns<<",\"prompt_ns\":"<<stats.prompt_ns
                     <<",\"allow_camera\":false,\"allow_walk\":false,\"allow_hand\":false}\n";
                proof.close();
                check(bool(proof),"operator_permission_record");
                const Ns limit=std::min(end,stats.key_ns+hardware_age);
                // Reacquire, never retimestamp a frame sampled before S. The
                // initial snapshot must itself fit in a position slot.
                auto before=f;
                for(;;){
                    check(now()<limit,"no_fresh_post_S_frame");
                    f=bus.rx.after(f.seq,limit);
                    const auto cancel=keys.read();
                    check(cancel!='x' && cancel!='h',"operator_cancelled");
                    if(f.mapped>=stats.key_ns && f.seq>last_dry && f.tick!=before.tick &&
                       R2Clock::prefer_pair(f,now(),stats.key_ns) &&
                       f.good(now(),reserve) && now()+reserve-f.mapped<slot)break;
                }
                check(f.mode==mode && body.linked() && link.alive() &&
                      bus.rx.body_gaps.load()==stats.gaps_at_key,"feedback_after_S");
                guard.observe(f,true);
                for(int j=0;j<29;j++)check(std::abs(anchor.q[j]-f.q[j])<.09,"posture_changed");
                bus.ownership();
                const auto approved=now();
                check(bus.rx.body_gaps.load()==stats.gaps_at_key && approved<limit && f.good(approved,reserve) &&
                      approved+reserve-f.mapped<slot,"expired_handover_frame");
                stats.takeoff=approved;
                return f;
            }
            if(now()>=next && f.seq>last_dry && f.good(now(),reserve) && now()+reserve-f.mapped<slot){
                f.flags=STANDBY;
                last_dry=f.seq;
                const auto started=now();
                const Ns generation=refresh_after;
                next=started+period;
                link.post(&f,frame_bytes);
                Batch discarded{};
                while(!link.read(discarded)){
                    (void)current();
                    if(!active_since)(void)read_key();
                    check(now()-started<warmup_timeout,"standby_actor_timeout");
                    link.wait_for_reply(started+warmup_timeout,false);
                }
                guard.verify(discarded,f,nullptr,false,nullptr,false);
                ++stats.standby_count;
                stats.standby_last=now();
                if(!active_since){
                    const auto ready=current();
                    if(!ready.seq || generation!=refresh_after || ready.gap_epoch!=f.gap_epoch)continue;
                    if(!R2Clock::timely(f,stats.standby_last))continue;
                    guard.observe(ready,true);
                    for(int j=0;j<29;j++)check(std::abs(anchor.q[j]-ready.q[j])<.09,"posture_changed");
                    hardware();bus.links();bus.ownership();
                    if(!current().seq || generation!=refresh_after)continue;
                    stats.body_matches=body.writer.publication_matched_status().current_count();
                    check(stats.body_matches>=2,"body_consumer_lost");
                    if(!stats.first_prompt_ns){
                        if(stats.verify_standby)std::cout<<"【待命验证，S 禁用，完成 5 秒有效待命后自动退出】\n";
                        else if(prompt_only)std::cout<<"【仅验证以下提示，按键接管已禁用，程序将在提示后自动退出】\n";
                        std::cout<<"仅限独立吊架全承重、近似站姿。双手空载，全活动范围净空，"
                               "无其他控制器，现场监护和独立急停就位。不得放下吊架或接触椅子。\n"
                               "按 S 确认以上条件并由 Metatron 接管站姿，29 轴可能突然运动。"
                               "单按 S，无需回车，5 秒有效。H 锁定保持，X 取消或阻尼退出并撤去主动支撑。"<<std::endl;
                    }else{
                        std::cout<<"反馈已复核。"<<(prompt_only?"验证模式，S 仍禁用。":"可重新单按 S。")
                                 <<"剩余 "<<(handover_valid-stats.standby_valid_ns)/1e9<<" 秒。"<<std::endl;
                    }
                    keys.clear(); // ignore all input queued before this prompt was printed
                    stats.prompt_ns=active_since=last_checked=now();
                    if(!stats.first_prompt_ns)stats.first_prompt_ns=active_since;
                    if(paused_at)++stats.standby_resumed;
                    event(active_since,paused_at?3:1,ready);
                    paused_at=0;
                    if(prompt_only && !stats.verify_standby)return {};
                    end=active_since+(handover_valid-stats.standby_valid_ns);
                }
            }else{
                link.wait_for_reply(active_since?end:outer,true);
            }
        }
    }
    void damp(){
        if(prompt_only)return;
        if(!stats.attempted || !bus.exclusive || mode<0 || stats.unknown)return;
        const auto packet=encode({},mode,true);
        for(int i=0;i<20;i++){
            bus.ownership();
            auto f=bus.rx.get();
            check(body.linked() && f.mode==mode && f.good(now()),"damping_feedback_or_link_lost");
            Trace row{2,stats.completed,i,stats.phase,stats.step,0,f.seq,f.tick,f.ready,f.mapped,
                      f.hand[0],f.hand[1],f.pose,now()};
            row.q=f.q;row.dq=f.dq;row.tau=f.tau;row.fingers=f.fingers;
            Ack wire{};
            copy_wire(wire,packet);row.cmd=wire.wires[0];
            row.begin=now();
            ++stats.damping_attempts;
            stats.unknown=true;
            try{body.writer.write(packet);}catch(...){
                damping.write(reinterpret_cast<const char*>(&row),sizeof row);
                throw;
            }
            row.end=now();row.ok=1;
            ++stats.damping;
            stats.unknown=false;
            damping.write(reinterpret_cast<const char*>(&row),sizeof row);
            std::this_thread::sleep_for(2500us);
        }
    }
    void write(const Position& p,const Sample& basis,const Sample& fresh,Ns due,int substep,
               const Batch* command,bool keep=false){
        check(!prompt_only,"prompt_only_no_write");
        check(!keep || (stats.completed && !revo && !awaiting_reply && stats.confirmed_seq>0 &&
                p.q==drive.q && p.kp==drive.kp && p.kd==drive.kd),"hold_not_committed");
        const auto message=encode(p,mode);
        const Ns prior=sent?sent:cadence.begin;
        const Ns deadline=std::min(cadence.stop(),revo?due+slot:rig_cutoff(due,fresh));
        const Ns pressed=stats.attempted?0:stats.key_ns;
        const bool opening=!keep && !revo && substep==0;
        auto valid=[&](Ns t){
            return !quitting && !bus.rx.bad && bus.exclusive && body.linked() && fresh.good(t) && t-fresh.mapped<slot
                && stats.gaps_at_key>=0 && bus.rx.body_gaps.load()==stats.gaps_at_key
                && fresh.mode==mode && t>=due && t<deadline && t>=prior && t-prior<period &&
                (stats.completed || substep!=0 || t-stats.key_ns<period) &&
                basis.pose<=t && t-basis.pose<pose_limit &&
                t-std::min(basis.hand[0],basis.hand[1])<hand_limit &&
                (substep!=2||t-basis.mapped<period);
        };
        if(!stats.attempted){
            // Recheck the actual pose again after inference, before energising.
            guard.observe(fresh,true);
            for(int j=0;j<29;j++)check(std::abs(fresh.q[j]-basis.q[j])<.09,"posture_changed");
        }else guard.observe(fresh,false);
        stats.actual_tilt=std::acos(std::clamp(guard.k.d->xmat[16*9+8],-1.,1.))*180./M_PI;
        stats.max_actual_tilt=std::max(stats.max_actual_tilt,stats.actual_tilt);
        guard.effort(p,fresh);
        bus.ownership();
        Trace row{keep?3:1,stats.completed,keep?stats.kept:substep,command?command->phase:stats.phase,
                  command?command->index:stats.step,keep?stats.confirmed_seq:basis.seq,fresh.seq,fresh.tick,fresh.ready,fresh.mapped,
                  fresh.hand[0],fresh.hand[1],fresh.pose,due};
        row.q=fresh.q;row.dq=fresh.dq;row.tau=fresh.tau;row.fingers=fresh.fingers;
        Ack intent{};
        copy_wire(intent,message);
        row.cmd=intent.wires[0];
        // R2 checks the same previous return before and after writing. For
        // the first changed row the 20 ms deadline belongs to the *original*
        // policy observation. Keep-alives always use current real feedback.
        const Sample& origin=(!keep && substep==2)?basis:fresh;
        auto& window=cadence.window;
        // The first actual dispatch can be later than the proposal check.
        // Budget failure here is a terminal zero-row result, never a DROP.
        if(opening){
            const auto check_at=now();
            const auto v=stats.release.budget(basis,6,check_at,due,stats.last_request,
                            stats.last_reply,pressed,prior,cadence.last_step);
            check(v.ok(),"s0_budget_before_dispatch");
        }
        try{
            auto admissible=[&](Ns t){
                return valid(t) && (!opening || row.begin ||
                    R2Clock::opening(basis,t,due,pressed,prior,cadence.last_step).ok());
            };
            window.run(prior,origin.arrival,origin.arrival-origin.mapped,period,now,admissible,[&]{
                row.begin=window.begin_ns;
                ++stats.attempted;
                if(keep)++stats.keep_attempts;
                stats.unknown=true;
                body.writer.write(message);
            },[&](Ns t){
                row.end=t;
                ++stats.returned;
                if(stats.returned==1)stats.first_written=t;
                else{
                    stats.write_spacing_min=std::min(stats.write_spacing_min,t-prior);
                    stats.write_spacing_max=std::max(stats.write_spacing_max,t-prior);
                }
                stats.last_written=t;
                stats.max_gap=std::max(stats.max_gap,t-prior);
                if(keep)++stats.kept;
                else copy_wire(ack,message);
            });
        }catch(...){
            if(row.begin)save(row);
            if(!row.begin)throw std::runtime_error("expired_before_dispatch");
            if(row.end)throw std::runtime_error("expired_after_dispatch");
            throw;
        }
        row.ok=1;
        if(!keep && !stats.first_changed && command && substep>=2){
            for(int j=0;j<29;++j)
                if(row.cmd[j]!=float(command->sample[0].q[j]))stats.first_changed=row.end;
        }
        cadence.returned(row.end);
        save(row);stats.unknown=false;
    }
    void submit_batch(Sample basis,Batch& proposal){
        check(proposal.phase==0 || (revo && stats.grasp && !stats.frozen),"rig_only");
        guard.verify(proposal,basis,stats.completed?&drive:nullptr,static_cast<bool>(revo),
                     revo?revo->prior():nullptr,stats.frozen);
        if(proposal.phase)revo->before(proposal,basis);
        requests.write(reinterpret_cast<const char*>(&basis),frame_bytes);
        requests.write(reinterpret_cast<const char*>(&proposal),sizeof proposal);
        check(bool(requests),"proposal_trace");
        stats.max_elapsed=std::max(stats.max_elapsed,now()-basis.mapped);
    }
    void check_live(){
        controls();
        bus.ownership();
        cadence.supervise(now());
        check(!bus.rx.bad && body.linked() && link.alive() &&
              bus.rx.body_gaps.load()==stats.gaps_at_key,"live_feedback_or_ownership_lost");
    }
    void service_hold(){
        check_live();
        if(cadence.hold_due(now())){
            // Unlike the old task controller, only the exact, fully returned
            // S0 endpoint is legal. This physical write has a separate type,
            // never an ACK, policy tick, movement or interpolation credit.
            auto f=stats.run.take(bus,cadence.next_write,false,true,cadence.stop());
            controls();
            write(drive,f,f,cadence.next_write,0,nullptr,true);
        }else link.wait_for_reply(std::min(cadence.next_write,cadence.stop()),true);
    }
    Sample ready_s0(std::optional<Sample>& queued){
        check(!revo && stats.completed && !awaiting_reply && stats.completed==cadence.accepted,
              "not_at_standing_endpoint");
        for(;;){
            check_live();
            Sample basis;
            if(queued){
                basis=*queued;queued.reset();
                check(cadence.request_seq==basis.seq,"wrong_forecast_frame");
            }else{
                // R2 reacquisition uses a new sensor sequence at the same
                // accepted count. No replay of the expired forecast.
                const Ns waiting=std::max(now(),cadence.next_sample);
                for(;;){
                    auto f=bus.rx.get();
                    const Ns t=now();
                    if(t>=cadence.next_sample && f.seq>cadence.request_seq && f.mode==mode &&
                       cadence.next_pair(f,t,waiting) &&
                       f.good(t,reserve) && t+reserve-f.mapped<slot){
                        basis=f;
                        forecast_start=t;
                        cadence.request(basis,t);
                        break;
                    }
                    service_hold();
                }
            }
            basis.flags=1024; // FORECAST_READY, no native command yet
            link.post(&basis,frame_bytes);
            std::array<Ns,3> r{};
            while(!link.ready(r))service_hold();
            const Ns t=now();
            check(r[0]==basis.seq && r[1]==stats.completed && basis.ready<=r[2] && r[2]<=t,
                  "forecast_receipt_disagreement");
            cadence.response_seen(t);
            check_live();
            // The two native latency rows need two real intervals. Do not
            // open a batch if that would already consume its validity budget.
            const bool expired=!stats.release.budget(basis,3,now(),cadence.next_write,forecast_start,
                                                    t,0,sent,cadence.last_step).ok();
            stats.forecast_events.push_back({basis.seq,stats.completed,basis.mapped,r[2],t,expired});
            if(!expired)return basis;
            basis.flags=2048; // DROP_FORECAST: never valid for a partial batch
            link.post(&basis,frame_bytes);
            cadence.drop_late(now(),r[1]);
            ++stats.discarded;
        }
    }
    void run(){
        check(!prompt_only,"prompt_only_no_control");
        stats.forecast_events.reserve(4096);
        const auto initial=wait_permission();
        cadence.start(stats.takeoff);
        cadence.request(initial,now());
        Ns tick=0;
        std::optional<Sample> next;
        for(;;){
            controls();bus.ownership();
            // wait_permission just completed the hardware and link checks.
            if(stats.completed && stats.completed%5==0){bus.links();hardware();}
            auto current=stats.completed?bus.rx.get():initial;
            check(current.good(now()) && current.mode==mode,"invalid_actor_basis");
            Sample basis=stats.completed&&!revo?ready_s0(next):(next?*next:current);
            if(stats.completed&&!revo)tick=cadence.next_write;
            next.reset();
            check(basis.mode==mode && now()-basis.mapped<period &&
                now()-std::min(basis.hand[0],basis.hand[1])<hand_limit &&
                now()-basis.pose<pose_limit,"expired_policy_sample");
            check(bus.rx.body_gaps.load()==stats.gaps_at_key,"body_feedback_gap_after_admission");
            basis.flags=ACTOR|(stats.frozen?HOLD:0);
            ack={};ack.seq=basis.seq;
            stats.last_request=now();
            stats.last_reply=0;
            if(!stats.completed){
                check(basis.mapped>=stats.key_ns && stats.last_request+reserve-basis.mapped<slot,
                      "expired_first_request");
                stats.first_seq=basis.seq;
                stats.first_mapped=basis.mapped;
                stats.first_request=stats.last_request;
                stats.first_deadline=std::min({basis.mapped+period-2*slot,stats.takeoff+period-2*slot,
                                               stats.key_ns+period})-reserve;
                stats.last_deadline=stats.first_deadline;
            }else if(revo){
                stats.last_deadline=std::min(tick+3*slot-reserve,basis.mapped+period);
            }else{
                // Only exact 37-tensor consumption remains after readiness.
                // Native.command must return before row 0 and before the
                // original policy sample's deadline less two latency rows.
                stats.last_deadline=std::min({cadence.deadline-2*slot,cadence.stop(),
                    tick+hardware_age,std::min(basis.hand[0],basis.hand[1])+hand_limit,
                    basis.pose+pose_limit})-reserve;
            }
            check(stats.last_request<stats.last_deadline,"expired_policy_request");
            link.post(&basis,frame_bytes);
            awaiting_reply=true;
            Batch proposal{};
            bool have=false;
            auto read_proposal=[&]{
                if(!link.read(proposal))return false;
                stats.last_reply=now();
                if(!stats.completed)stats.first_reply=stats.last_reply;
                check(stats.last_reply<stats.last_deadline,"native_actor_late");
                submit_batch(basis,proposal);
                have=true;
                return true;
            };
            auto receive=[&]{
                while(!read_proposal()){
                    controls();bus.ownership();
                    check(now()<stats.last_deadline,"native_actor_late");
                    link.wait_for_reply(stats.last_deadline,true);
                }
            };
            if(!stats.completed){
                std::cout<<"已收到 S，正在核对新反馈生成的首拍，尚未发令。"<<std::endl;
                receive();
                tick=now();
                stats.first_ready=tick;
                check(tick<stats.first_deadline,"first_policy_expired");
            }else if(!revo)receive();
            if(!revo){
                const Ns checked=now();
                const auto b=stats.release.budget(basis,stats.completed?5:4,checked,tick,
                    stats.last_request,stats.last_reply,stats.completed?0:stats.key_ns,
                    sent?sent:cadence.begin,cadence.last_step);
                batch_due=b.at;
                check(b.ok(),"s0_budget_after_validation");
            }
            // Native.samples fixes the first two rows of every following frame to the
            // last committed drive. No speculative target or stale pose enters them.
            for(int i=0;i<8;i++){
                if(!have){
                    if(i==2)receive();
                    else read_proposal();
                }
                controls();bus.ownership();
                Ns hard=std::min({cadence.stop(),std::min(basis.hand[0],basis.hand[1])+hand_limit,
                                  basis.pose+pose_limit});
                if(!stats.attempted)hard=std::min(hard,stats.key_ns+period);
                if(i==2)hard=std::min(hard,basis.mapped+period);
                Sample s;
                const Ns watchdog=cadence.stop(),key=stats.attempted?0:stats.key_ns;
                auto record_step=[&](Ns finish,Ns code){
                    stats.release.step(basis,s.seq?s:stats.run.missed_input,i,tick,stats.run.wake_ns,
                        stats.run.decision_ns,finish,code,1,batch_due,key,watchdog);
                };
                try{s=stats.run.take(bus,tick,false,!revo,hard);}
                catch(...){
                    if(stats.run.missed_input.seq)record_step(now(),3);
                    throw;
                }
                // Keep terminal cancellation live across the scheduled wait.
                controls();
                if(revo){
                    revo->observe(s);
                    guard.observe(s,false,true);
                    if(have && proposal.phase && stats.frozen && i<=2)
                        throw std::runtime_error("grip_stop_before_hand_dispatch");
                }
                try{write(have?proposal.sample[i]:drive,basis,s,tick,i,have?&proposal:nullptr);}
                catch(...){record_step(now(),stats.unknown?7:4);throw;}
                record_step(sent,0);
                if(have && proposal.phase && i==2)revo->submit(proposal,basis,s,tick,ack);
                // This deadline is set only by an actual return. A long wake
                // never compresses the following rows into a catch-up burst.
                const Ns anchor=revo?tick:sent;
                if(!next && have && i>=(revo?3:5) && i<7 && constant_tail(proposal,ack)){
                    const auto candidate=bus.rx.get();
                    const Ns t=now(),effect=anchor+(10-i)*slot;
                    const Ns headroom=revo?reserve:2*slot;
                    if((revo || t>=cadence.next_sample) && candidate.seq>basis.seq &&
                       candidate.tick!=basis.tick && candidate.mode==mode &&
                       candidate.good(t,reserve) && t+reserve-candidate.mapped<slot &&
                       effect+headroom-candidate.mapped<period &&
                       effect+5*slot+headroom-std::min(candidate.hand[0],candidate.hand[1])<hand_limit){
                        next=candidate;
                        if(!revo){forecast_start=t;cadence.request(candidate,t);}
                        next->flags=ACTOR|PREFETCH|(stats.frozen?HOLD:0);
                        link.post(ack);
                        link.post(&*next,frame_bytes);
                        ++stats.prefetches;
                    }
                }
                tick=anchor+slot;
            }
            check(have && ack.accepted==8,"incomplete_cycle");
            if(proposal.phase)revo->finish(proposal,ack);
            if(stats.frozen && revo)revo->freeze();
            drive=proposal.sample.back();
            cadence.commit();
            ++stats.completed;
            stats.confirmed_seq=basis.seq;
            if(!stats.first_cycle)stats.first_cycle=sent;
            if(stats.cycle_at)stats.policy_peak_interval=std::max(stats.policy_peak_interval,sent-stats.cycle_at);
            stats.cycle_at=sent;
            stats.phase=proposal.phase;stats.step=proposal.index;
            awaiting_reply=false;
            link.post(ack);
            if(stats.completed==1)std::cout<<"第一拍 8 次本体写入已返回。继续原生保持，H 锁定保持，X 阻尼退出。"<<std::endl;
        }
    }
    bool execute(){
        try{run();}
        catch(const std::exception& e){
            stats.reason=e.what();
            // A returned eighth write may still violate a post-write guard.
            // Record its exact bytes with a terminal fault. Never repeat a final ACK.
            if(awaiting_reply){
                awaiting_reply=false;
                ack.fault=1;
                try{link.post(ack);}catch(...){}
            }else if(stats.completed){
                // A forecast reply may still be in flight on X. Discard its
                // unsubmitted tensors at the actor without inventing an ACK.
                const std::array<Ns,4> finish{4096,stats.completed,stats.confirmed_seq,stats.discarded};
                try{link.post(finish);}catch(...){}
            }
            try{damp();}
            catch(...){stats.reason+="_damping_unconfirmed";}
            trace.flush();requests.flush();damping.flush();
            if(!trace || !requests || !damping){stats.unknown=true;stats.reason+="_trace_incomplete";}
            if(stats.attempted && stats.damping!=20)
                std::cerr<<"无法确认原生阻尼提交完整，现场请立即按独立保护流程处置。"<<std::endl;
            return stats.shutdown && !stats.unknown && stats.damping==20;
        }
        return false;
    }
};
#endif
} // namespace field

int main(int argc,char** argv)try{
    using namespace field;
    if(argc==2 && std::string(argv[1])=="--check"){
        check_grip();
        return selfcheck();
    }
    check(argc==6,"private_invocation");
#ifdef NO_TX
    check(std::string(argv[1])=="--listen" || std::string(argv[1])=="--view" ||
          std::string(argv[1])=="--r2" || std::string(argv[1])=="--stream","listen_only");
#else
    check((std::string(argv[1])=="--rig" || std::string(argv[1])=="--prompt" ||
           std::string(argv[1])=="--standby") &&
          isatty(0) && isatty(1) && tcgetpgrp(0)==getpgrp(),"scope");
#endif
    Link link(std::stoi(argv[2]));
    lock_file(std::stoi(argv[3]),OPERATOR_LOCK);
    std::filesystem::path out=std::filesystem::canonical(argv[5]);
    check(out.parent_path()==std::filesystem::canonical(STORE) &&
          out.filename().string().starts_with("chair3-preflight-") &&
          !std::filesystem::exists(out/"owner.json") && !std::filesystem::exists(out/"submissions.bin"),
          "run_directory");
    for(auto s:{SIGINT,SIGTERM,SIGHUP,SIGTSTP,SIGQUIT})signal(s,signal_handler);
    signal(SIGPIPE,SIG_IGN);
    check(!prctl(PR_SET_PDEATHSIG,SIGTERM)&&getppid()!=1,"orphan");
    CpuScope receivers({16,17});
    Bus bus(std::stoi(argv[4]));
    receivers.restore();
    Checks guard;
    Metrics metrics;
    int rc=3;
    try{
        Readiness admission{bus,guard,link,metrics};
#ifdef NO_TX
        if(std::string(argv[1])=="--view"){
            admission.view(out);metrics.reason="exposure_paired_no_authority";rc=0;
        }else if(std::string(argv[1])=="--stream"){
            admission.stream_s0();
            metrics.reason="stream_observation_complete_no_authority";rc=0;
        }else if(std::string(argv[1])=="--r2"){
            admission.verify(true);
            admission.admission(true);
            admission.survey_first();
            metrics.reason="r2_read_only_checks_complete_no_authority";rc=0;
        }else{
            admission.verify();admission.admission();
            metrics.reason="listener_passed_no_authority";rc=0;
        }
#else
        metrics.verify_standby=std::string(argv[1])=="--standby";
        metrics.prompt_only=metrics.verify_standby || std::string(argv[1])=="--prompt";
        admission.prepare_s0();
        Transport host(bus,guard,metrics,link,out);
        if(metrics.prompt_only){
            (void)host.wait_permission();
            check(metrics.prompt_ns>0 && metrics.standby_count && !metrics.key_ns && !metrics.takeoff &&
                  !metrics.attempted && !metrics.hand_attempts && !metrics.damping_attempts,"invalid_prompt_exit");
            if(metrics.verify_standby){
                check(metrics.standby_valid_ns==handover_valid && metrics.standby_pauses==metrics.standby_resumed
                      && metrics.standby_end_ns-metrics.first_prompt_ns>=handover_valid,
                      "incomplete_standby");
                metrics.reason="standby_window_complete_no_authority";
            }else metrics.reason="prompt_reached_no_authority";
            rc=0;
        }else if(host.execute())rc=0;
#endif
    }catch(const std::exception& e){metrics.reason=e.what();}
    metrics.save(guard,out,bus);
    std::cout<<"3.0 原生宿主返回 "<<metrics.reason<<"，本体写入返回 "<<metrics.returned
             <<"，左右手 "<<metrics.ld<<" / "<<metrics.rd<<"，阻尼 "<<metrics.damping<<std::endl;
    return rc;
}catch(const std::exception& e){std::cerr<<"g0001 "<<e.what()<<std::endl;return 3;}
