#include "idle.hpp"
#include "feedback_budget.hpp"
#include <filesystem>
#include <iomanip>
#include <string_view>

namespace station {
namespace fs=std::filesystem;
#ifdef RSI3_INIT
#include "entry_session.hpp"
#endif
volatile sig_atomic_t quit=0;
void interrupt(int){quit=1;}
void lock_identity(int fd,const char* path){
    struct stat a{},b{};
    check(fd>=3 && !fstat(fd,&a) && !lstat(path,&b) && S_ISREG(a.st_mode) &&
          a.st_uid==getuid() && a.st_dev==b.st_dev && a.st_ino==b.st_ino &&
          !flock(fd,LOCK_EX|LOCK_NB),"station_lock_missing");
}

struct Stats {
    Ns first=0,end=0,requests=0,replies=0,timely=0,late=0,accepted=0,history=0;
    Ns hold=0,attempts=0,returned=0,damp_attempts=0,damped=0;
    Ns first_key=0,exit_key=0,hold_key=0,prompt=0,first_return=0,last_return=0;
    Ns matches=0,waited=0;
    Ns warm_count=0,warm_max=0,warm_last=0,warm_seq=0,warm_drain=0;
    Ns first_sample=0,first_request=0,first_worker_begin=0,first_worker_end=0,first_received=0;
    bool standby=false;
    Ns max_gap=0,max_response=0,max_age=0,max_step_gap=0,source_gaps=0,rx_gaps=0;
    Ns last_timely=0,supply_gap=0;
    double tilt_peak=0,effort=0,change=0,first_delta=0;
    bool unknown=false;
    int clipped=0;
    Ns reserve_drops=0,hold_deferrals=0,hand_waits=0,hand_wait_start=0,max_hand_wait=0;
    Ns final_slack=0,final_basis=0,final_begin=0,final_return=0,damping_wait_ns=0;
    Ns rejected_basis_mask=0,stop_mask=0,stop_seen=0,stop_time=0;
    std::array<Ns,4> stop_ages{};
    std::string damping_error;
    void snapshot(const Sample& s,Ns at){
        stop_time=at;stop_seen=s.seq;stop_mask=s.invalid(at);
        stop_ages={at-s.mapped,at-s.hand[0],at-s.hand[1],at-s.pose};
    }
    void timing(const fs::path& path)const{
        std::ofstream f(path/"submission.json");
        std::string why=damping_error;
        for(char& c:why)if(c=='"'||c=='\\'||c<32)c='_';
        f<<"{\"schema\":\"s0-submission-timing/1\",\"reserve_drops\":"<<reserve_drops
         <<",\"preheat_completed\":"<<warm_count<<",\"preheat_last_ns\":"<<warm_last
         <<",\"preheat_max_ns\":"<<warm_max<<",\"preheat_sample_seq\":"<<warm_seq
         <<",\"preheat_drain_ns\":"<<warm_drain<<",\"first_sample_ns\":"<<first_sample
         <<",\"first_request_ns\":"<<first_request<<",\"first_worker_begin_ns\":"<<first_worker_begin
         <<",\"first_worker_end_ns\":"<<first_worker_end<<",\"first_received_ns\":"<<first_received
         <<",\"hold_deferrals\":"<<hold_deferrals<<",\"hand_waits\":"<<hand_waits
         <<",\"max_hand_wait_ns\":"<<max_hand_wait
         <<",\"last_rejected_basis_mask\":"<<rejected_basis_mask
         <<",\"last_submission_basis\":"<<final_basis<<",\"last_submission_begin\":"<<final_begin
         <<",\"last_submission_return\":"<<final_return<<",\"last_begin_slack_ns\":"<<final_slack
         <<",\"stop_ns\":"<<stop_time<<",\"stop_state_seq\":"<<stop_seen
         <<",\"stop_invalid_mask\":"<<stop_mask
         <<",\"stop_ages_ns\":{\"body\":"<<stop_ages[0]<<",\"left\":"<<stop_ages[1]
         <<",\"right\":"<<stop_ages[2]<<",\"vio\":"<<stop_ages[3]<<"}"
         <<",\"damping_wait_ns\":"<<damping_wait_ns<<",\"damping_error\":\""<<why<<"\"}\n";
        f.close();check(bool(f),"submission_report_failed");
    }
    std::string reason="unstarted";
    void save(const fs::path& path) const {
        std::ofstream f(path/"native.json");
        auto why=reason;
        for(auto& c:why)if(c=='"' || c=='\\' || (unsigned char)c<32)c='_';
        f<<std::boolalpha<<std::setprecision(12)
          <<"{\"schema\":\"rsi3-s0-native/1\",\"mode\":\"Teleop\",\"dofs\":29,"
          <<"\"history\":\"on_command_accepted\",\"controller\":\"MetatronController\",\"reason\":\""<<why<<"\""
#ifdef NO_TX
          <<",\"no_tx\":true"
#else
          <<",\"no_tx\":false"
#endif
          <<",\"start_ns\":"<<first<<",\"end_ns\":"<<end<<",\"requests\":"<<requests
          <<",\"replies\":"<<replies<<",\"timely\":"<<timely<<",\"late\":"<<late
          <<",\"accepted\":"<<accepted<<",\"history_commits\":"<<history<<",\"hold_packets\":"<<hold
          <<",\"body_attempts\":"<<attempts<<",\"body_returned\":"<<returned
          <<",\"damping_attempts\":"<<damp_attempts<<",\"damping_returned\":"<<damped
          <<",\"prompt_ns\":"<<prompt<<",\"key_S_ns\":"<<first_key<<",\"key_H_ns\":"<<hold_key
          <<",\"standby_only\":"<<standby<<",\"body_matches\":"<<matches<<",\"waited_ns\":"<<waited
          <<",\"key_X_ns\":"<<exit_key<<",\"unknown\":"<<unknown
          <<",\"first_return_ns\":"<<first_return<<",\"last_return_ns\":"<<last_return
          <<",\"max_send_gap_ns\":"<<max_gap<<",\"max_policy_gap_ns\":"<<max_step_gap
          <<",\"max_response_ns\":"<<max_response<<",\"max_input_age_ns\":"<<max_age
          <<",\"max_timely_gap_ns\":"<<supply_gap<<",\"source_gaps\":"<<source_gaps
          <<",\"rx_gaps\":"<<rx_gaps<<",\"peak_tilt_deg\":"<<tilt_peak<<",\"peak_effort_ratio\":"<<effort
          <<",\"first_target_delta_rad\":"<<first_delta<<",\"maximum_measured_delta_rad\":"<<change
          <<",\"native_limit_count\":"<<clipped<<",\"finger_writes\":0,\"physical_acceptance\":null}\n";
        f.close();check(bool(f),"native_report_failed");
    }
};
// All wire receipts are distinct from proposals. No recording can be used as input.
struct Trace {
    Ns kind,proposal,state,tick,stamp,mapped,ready,left,right,pose,begin,end,returned;
    Row q,dq,tau;
    std::array<float,87> wire{};
    std::array<double,7> imu;
};
static_assert(sizeof(Trace)==1208 && offsetof(Trace,wire)==800 && offsetof(Trace,imu)==1152);
struct PolicyRow {Ns seq,mapped,request,produced,received,decision,status;Row measured;Position output;};
static_assert(sizeof(PolicyRow)==984);
struct Journal {
    std::ofstream inputs,wires;
    explicit Journal(const fs::path& out):inputs(out/"policy.bin",std::ios::binary),
            wires(out/"writes.bin",std::ios::binary){check(inputs && wires,"journal_open");}
    void policy(const PolicyRow& r){
        inputs.write((const char*)&r,sizeof r);check(bool(inputs),"policy_log_failed");
    }
    void wire(const Trace& r){
        wires.write((const char*)&r,sizeof r);check(bool(wires),"wire_log_failed");
    }
    void finish(){
        inputs.flush();wires.flush();check(inputs && wires,"journal_flush");
    }
};
#ifndef NO_TX
struct Console {
    termios before{};
    Console(){
        check(isatty(0) && isatty(1) && tcgetpgrp(0)==getpgrp() && !tcgetattr(0,&before),"operator_required");
        auto t=before;t.c_lflag&=~(ICANON|ECHO);t.c_iflag&=~(IXON|IXOFF);
        t.c_cc[VMIN]=0;t.c_cc[VTIME]=0;
        check(!tcsetattr(0,TCSANOW,&t),"terminal_setup");
    }
    ~Console(){tcsetattr(0,TCSAFLUSH,&before);}
    char read_key(){
        check(!quit && tcgetpgrp(0)==getpgrp(),"terminal_lost");
        unsigned char b[64];auto n=read(0,b,sizeof b);
        check(n>=0,"terminal_read");
        for(int i=0;i<n;i++)if(b[i]=='x'||b[i]=='X'||b[i]==27)return 'x';
        for(int i=0;i<n;i++)if(b[i]=='h'||b[i]=='H')return 'h';
#ifdef RSI3_INIT
        if(n==1 && (b[0]=='a'||b[0]=='A'))return 'a';

#endif
        return n==1 && (b[0]=='s'||b[0]=='S')?'s':0;
    }
};
#endif

struct Session {
    Bus& bus;
    Inference& worker;
    Stats& stats;
    Journal& journal;
    Checks guard;
    R2Clock clock;
    Ns mode=-1,last_state=0,checked=0,source_epoch=0;
    Sample origin{};
    Position last{};
    bool active=false;
#ifdef RSI3_INIT
    EntrySession entry;
#endif
#ifndef NO_TX
    Console console;
    std::optional<dds::pub::Publisher> pub;
    std::optional<dds::pub::DataWriter<Low>> writer;
#endif
    Session(Bus& b,Inference& w,Stats& m,Journal& j):bus(b),worker(w),stats(m),journal(j){}
    Sample current(){
        check(!quit,"signal");
        bus.ownership();
        const auto t=now();
        if(t>=checked){hardware();bus.links();checked=t+100*ms;}
        const auto s=bus.rx.get();
        check(s.mode==mode && s.source_gap_epoch==source_epoch,"source_or_mode_changed");
        if(s.seq>last_state){
#ifdef RSI3_INIT
            try {guard.observe(s,false);}
            catch(const std::exception& e){
                if(std::string_view(e.what())=="hardware_angle_protection")
                    entry.angle_fault("measured",s,guard.k,nullptr);
                throw;
            }
#else
            guard.observe(s,false);
#endif
        }
        for(int j=0;j<29;++j)stats.change=std::max(stats.change,std::abs(s.q[j]-origin.q[j]));
        return s;
    }
    Sample align(){
        hardware();
        const Ns end=now()+12*1000*ms;
        {
            std::lock_guard g(bus.rx.mu);
            bus.rx.vio.begin_alignment(now());
        }
        Ns reported=0;
        for(;;){
            check(!quit && now()<end,"alignment_timeout");
            bus.ownership();
            auto s=bus.rx.get();
            Ns resets,source_gap,receive_gap;
            {
                std::lock_guard g(bus.rx.mu);
                const auto& v=bus.rx.vio;
                resets=v.gap_resets;
                source_gap=v.last_reset_source_gap;receive_gap=v.last_reset_receive_gap;
            }
            if(resets && !reported){
                reported=resets;
                std::cout<<"VIO 启动跳帧，源间隔 "<<source_gap/1e6<<" ms，接收间隔 "
                         <<receive_gap/1e6<<" ms。已清除未完成窗口，自动等待连续 "
                         <<Vio::required<<" 帧，无需重启。"<<std::endl;
            }
            if(s.good(now())){
                guard.observe(s,false);bus.links();
                if(resets)std::cout<<"VIO 已重新同步并完成本体配对，启动跳帧重置 "
                                   <<resets<<" 次，尚未接管。"<<std::endl;
                bus.latched=true;mode=s.mode;source_epoch=s.source_gap_epoch;origin=s;
                return s;
            }
            std::this_thread::sleep_for(1ms);
        }
    }
    void validate(const Position& output,const Sample& s){
#ifdef RSI3_INIT
        bool checking_target=false;
        try{
#endif
        guard.observe(s,false);
        guard.effort(output,s);
#ifdef RSI3_INIT
        checking_target=true;
#endif
        guard.k.fk(s,output.q);
#ifdef RSI3_INIT
        }catch(const std::exception& e){
            if(std::string_view(e.what())=="hardware_angle_protection")
                entry.angle_fault(checking_target?"target":"measured",s,guard.k,checking_target?&output:nullptr);
            throw;
        }
#endif
    }
#ifndef NO_TX
    bool linked(){return writer && writer->publication_matched_status().current_count()>=2;}
    char controls(){
        const char key=console.read_key();
        if(stats.standby)return 0; // consume all input and never enable S/A/H/X
#ifdef RSI3_INIT
        entry.key(key);
#endif
        if(key=='x'){
            stats.exit_key=now();throw std::runtime_error(active?"operator_exit":"operator_cancel");
        }
        if(key=='h' && !stats.hold_key){
            stats.hold_key=now();std::cout<<"H 已锁定保持，X 阻尼退出。"<<std::endl;
        }
        return key;
    }
    Sample wait_start(const fs::path& out){
        // No claim, service repair or mode switching is hidden in this process.
        pub.emplace(bus.dp);
        writer.emplace(*pub,bus.body.topic,pub->default_datawriter_qos()
                <<Reliability::Reliable(dds::core::Duration::from_millisecs(1))<<History::KeepLast(1));
        bus.body.own=writer->instance_handle();
        const Ns limit=now()+4*1000*ms;
        while(!linked()||bus.body.reader.subscription_matched_status().current_count()<bus.body.registered+1){
            controls();check(now()<limit,"body_consumer_unavailable");std::this_thread::sleep_for(5ms);
        }
        auto at=current();
        check(at.good(now()),"standby_state");
        guard.observe(at,true);controls();
        stats.matches=writer->publication_matched_status().current_count();
        check(stats.matches>=2,"body_consumer_lost");
        // Match the live inference cadence without entering the issuance loop.
        // Consume every warm reply (timing only) before ownership or exit.
        Ns outstanding=0,due=0;
        auto poll_warm=[&]{
            if(!outstanding)return;
            Ns finished=0;
            if(worker.warm_finished(finished)){
                stats.warm_last=finished-outstanding;
                stats.warm_max=std::max(stats.warm_max,stats.warm_last);
                ++stats.warm_count;outstanding=0;
            }else check(now()-outstanding<warmup_timeout,"preheat_worker_timeout");
        };
        auto keep_warm=[&](const Sample& s){
            const Ns t=now();
            if(!outstanding && t>=due && s.seq>stats.warm_seq && FeedbackBudget::can_start(s,t)){
                outstanding=t;due=t+period;stats.warm_seq=s.seq;
                worker.warm_request(s);
            }
        };
        std::cout<<"正在预热 Teleop、FK、策略和双臂 IK。未接管，请等待提示。"<<std::endl;
        const Ns ready_until=now()+4*1000*ms;
        while(stats.warm_count<3){
            controls();check(linked(),"subscriber_lost");
            const auto sample=current();
            poll_warm();
            if(stats.warm_count>=3)break;
            check(now()<ready_until,"preheat_feedback_timeout");
            keep_warm(sample);
            std::this_thread::sleep_for(200us);
        }
        check(!outstanding && !worker.policy.commits && !worker.policy.primary &&
              !worker.policy.view.ik.committed && !worker.policy.view.hand_task.accepted().step,
              "preheat_history_changed");
        std::cout<<"完整预热完成，最近一拍 "<<stats.warm_last/1e6<<" ms。待命中持续预热。"<<std::endl;
        if(stats.standby)std::cout<<"【仅验证 Teleop 待命，全部按键禁用，5 秒后自动退出】"<<std::endl;
        else std::cout<<"独立吊架全承重、全范围净空、监护和独立急停就位。保持吊架，不行走、不接触物体。\n"
                   "单按 S 直接进入 Metatron 静止 Teleop 并锚定双手。不经 Idle，29 轴可能突然出力。A 等提示，H 锁定，X 取消或阻尼退出并撤去主动支撑。"<<std::endl;
        check(tcflush(0,TCIFLUSH)==0,"clear_input");
        stats.prompt=now();
        for(;;){
            auto s=current();check(linked(),"subscriber_lost");
            poll_warm();
            const auto input=controls();
            stats.waited=now()-stats.prompt;
            if(stats.standby && stats.waited>=5000*ms){
                if(outstanding){std::this_thread::sleep_for(100us);continue;}
                check(s.good(now()),"standby_feedback_expired");
                return {};
            }
            if(!stats.standby && input=='s'){
                const Ns key=now();
                if(!s.good(key)){std::cout<<"此刻反馈无效，未接管，本次按键作废。"<<std::endl;continue;}
                guard.observe(s,true);
                hardware();bus.links();bus.ownership();
                std::ofstream proof(out/"permission.json");
                proof<<"{\"scope\":\"s0_rig\",\"key\":\"S\",\"key_ns\":"<<key<<",\"prompt_ns\":"<<stats.prompt<<"}\n";
                proof.close();check(bool(proof),"permission_evidence");
                stats.first_key=key;
                do{
                    controls();check(now()-key<hardware_age,"no_new_state_after_key");
                    s=bus.rx.after(s.seq,key+hardware_age);
                }while(s.mapped<key || !s.good(now(),reserve));
                // If S coincides with a warm inference, retire it under the
                // original key deadline. Never restart the budget at completion.
                const Ns drain=now();
                while(outstanding){
                    controls();poll_warm();
                    check(now()-key<period,"first_command_timed_out");
                    if(outstanding)std::this_thread::sleep_for(60us);
                }
                stats.warm_drain=now()-drain;
                s=current();
                check(s.mapped>=key && s.seq>stats.warm_seq && s.good(now(),reserve) &&
                      s.mode==mode && s.source_gap_epoch==source_epoch && linked(),"handover_drift");
                guard.observe(s,true);bus.ownership();
                return s;
            }
            keep_warm(s);
            std::this_thread::sleep_for(1ms);
        }
    }
    Trace make_trace(Ns kind,Ns seq,const Sample& s,const Low& msg){
        Trace r{kind,seq,s.seq,s.tick,s.stamp,s.mapped,s.ready,s.hand[0],s.hand[1],s.pose,
                0,0,0,s.q,s.dq,s.tau,{},s.imu};
        for(int j=0;j<29;++j){
            auto& v=msg.motor_cmd()[j];
            r.wire[j]=v.q();r.wire[j+29]=v.kp();r.wire[j+58]=v.kd();
        }
        return r;
    }
    bool send(const Position& pos,const Sample& basis,const Sample& s,bool hold){
        check(!stats.standby && stats.first_key>0,"teleop_output_without_S");
        check(!stats.standby && stats.first_key && s.seq>last_state && s.mode==mode && linked(),"invalid_write");
        if(hold)check(active && stats.accepted && pos.q==last.q && pos.kp==last.kp &&
                      pos.kd==last.kd,"hold_only_confirmed_target");
        validate(pos,s);
        Low msg=encode(pos,int(mode));
        Trace r=make_trace(hold?2:1,hold?stats.accepted:basis.seq,s,msg);
        controls();bus.ownership();
#ifdef RSI3_INIT
        if(!hold && entry.withdrawn(worker.policy.view))return false;
#endif
        const Ns previous=clock.last_sent?clock.last_sent:clock.begin;
        const Ns stop=clock.stop();
        // This is still a zero-dispatch refusal. A hold must also have enough
        // time to finish, and all the ordinary post-write checks still apply.
        if(!FeedbackBudget::can_submit(basis,s,now(),stop)){
            if(hold)++stats.hold_deferrals;else ++stats.reserve_drops;
            return false;
        }
        auto& w=clock.window;
        struct NoDispatch {};
        auto valid=[&](Ns t){
            if(quit || !linked() || bus.rx.bad || !bus.exclusive || s.source_gap_epoch!=source_epoch)
                return false;
            if(!w.returned){
                // Check before entering the real write callback. No failure
                // inside the write may be reclassified as a zero-dispatch.
                const Ns actual=now();
                if(!FeedbackBudget::can_submit(basis,s,actual,stop))throw NoDispatch{};
                stats.final_slack=FeedbackBudget::until(basis,s,stop)-actual;
                stats.final_basis=basis.seq;stats.final_begin=actual;stats.final_return=0;
            }
            return t<FeedbackBudget::until(basis,s,stop) && s.good(t) && R2Clock::timely(basis,t);
        };
        try{
            w.run(previous,basis.arrival,basis.arrival-basis.mapped,period,now,valid,[&]{
                r.begin=w.begin_ns;stats.unknown=true;++stats.attempts;
                writer->write(msg);
            },[&](Ns t){r.end=t;r.returned=1;stats.final_return=t;++stats.returned;});
        }catch(const NoDispatch&){
            if(hold)++stats.hold_deferrals;else ++stats.reserve_drops;
            return false;
        }catch(...){if(r.begin)journal.wire(r);throw;}
        journal.wire(r);
        if(clock.last_sent)stats.max_gap=std::max(stats.max_gap,r.end-clock.last_sent);
        else stats.first_return=r.end;
        stats.last_return=r.end;
        last_state=s.seq;
        clock.returned(r.end);
        if(hold)++stats.hold;
        else{
            worker.policy.commit(basis.seq,msg);
            if(clock.last_step)stats.max_step_gap=std::max(stats.max_step_gap,r.end-clock.last_step);
            clock.commit();last=pos;stats.accepted=clock.accepted;active=true;
#ifdef RSI3_INIT
            entry.commit(worker.policy.view,r.end,stats.accepted,basis.seq);
#endif
        }
        stats.unknown=false;
        return true;
    }
    void damp(){
        if(stats.standby || !stats.attempts || !bus.exclusive || stats.unknown || !writer)return;
        const auto msg=encode({},int(mode),true);
        // Wait at most one policy period in total if only the hand pair is
        // late. No position output, no retry after an attempted write.
        Ns remaining=period;
        for(int j=0;j<20;j++){
            bus.ownership();
            auto s=bus.rx.get();
            if(remaining>0 && FeedbackBudget::only_late_hand(s,now())){
                const Ns start=now(),until=start+remaining;
                while(now()<until && FeedbackBudget::only_late_hand(s,now())){
                    check(linked() && s.mode==mode && !bus.rx.bad,"damping_link_changed");
                    s=bus.rx.after(s.seq,until);
                    bus.ownership();
                }
                const Ns waited=now()-start;
                stats.damping_wait_ns+=waited;
                remaining=std::max<Ns>(0,remaining-waited);
                check(waited<=until-start,"damping_wait_expired");
            }
            check(linked() && s.mode==mode && s.good(now()) && !bus.rx.bad,"damping_unavailable");
            Trace row=make_trace(3,0,s,msg);
            ++stats.damp_attempts;stats.unknown=true;row.begin=now();
            try{writer->write(msg);}catch(...){journal.wire(row);throw;}
            row.end=now();row.returned=1;++stats.damped;journal.wire(row);stats.unknown=false;
            std::this_thread::sleep_for(2500us);
        }
    }
#endif
    void run(const fs::path& out){
        const auto aligned=align();
        timer_setup(true);
#ifdef NO_TX
        (void)out;
        auto first=aligned;
        std::cout<<"S0 原生 Idle 连续只读。未建立任何运动发布端。"<<std::endl;
#else
        (void)aligned;
        auto first=wait_start(out);
        if(stats.standby){
            check(!stats.first_key && !stats.attempts && !stats.damp_attempts,"unexpected_standby_action");
            stats.reason="native_standby_no_authority";
            return;
        }
#endif
        origin=first;
        worker.policy.start(first);
        stats.first=now();
        clock.start(stats.first_key?stats.first_key:stats.first);
#ifdef NO_TX
        const Ns end=stats.first+12000*ms;
#endif
        Ns prior_seq=0,request=0,produced=0;
        bool pending=false,available=false;
        Ns arrived=0;
        Sample basis;
        Position target;
        for(;;){
#ifndef NO_TX
            controls();clock.supervise(now());
            check(linked(),"subscriber_lost");
#endif
            auto s=current();
#ifdef RSI3_INIT
            entry.update(s,stats.first_return);
#endif
            const Ns t=now();
            if(pending && !available && worker.receive(target,produced)){
                arrived=now();
                if(!stats.first_received)stats.first_received=arrived;
                available=true;
            }
            // A reply can coincide with the state used for a position hold.
            // Keep it pending for a genuinely newer state, within the same
            // original deadline. No resend, resampling or second inference.
            if(available && (now()+reserve>=FeedbackBudget::policy_until(basis) ||
                             (s.seq>last_state && s.good(now(),reserve)))){
                const auto reply=now();
                ++stats.replies;
                stats.max_response=std::max(stats.max_response,arrived-request);
                stats.max_age=std::max(stats.max_age,reply-basis.mapped);
                if(stats.replies==1)for(int j=0;j<29;j++)
                    stats.first_delta=std::max(stats.first_delta,std::abs(target.q[j]-basis.q[j]));
                const bool valid=R2Clock::timely(basis,reply+reserve) && s.seq>last_state &&
                    s.good(reply,reserve) && reply+reserve<FeedbackBudget::policy_until(basis) &&
                    reply+reserve<FeedbackBudget::current_until(s);
                if(!valid){
                    if(R2Clock::timely(basis,reply))++stats.reserve_drops;
                    stats.rejected_basis_mask=(reply+reserve>=basis.mapped+period?4:0) |
                      (reply+reserve>=basis.hand[0]+hand_limit?8:0) |
                      (reply+reserve>=basis.hand[1]+hand_limit?16:0) |
                      (reply+reserve>=basis.pose+FeedbackBudget::motion_pose_limit?32:0);
                }
                if(valid){
                    ++stats.timely;
                    stats.supply_gap=std::max(stats.supply_gap,reply-(stats.last_timely?stats.last_timely:stats.first));
                    stats.last_timely=reply;
                }else ++stats.late;
#ifdef NO_TX
                if(valid)validate(target,s);
                worker.policy.discard_unissued(basis.seq);
                journal.policy({basis.seq,basis.mapped,request,produced,arrived,now(),valid?0:1,basis.q,target});
                if(!valid)clock.request_new_input(reply);
#else
                bool issued=false;
                try{
                    issued=valid && send(target,basis,s,false);
                }catch(...){
                    if(stats.unknown)
                        journal.policy({basis.seq,basis.mapped,request,produced,arrived,now(),3,basis.q,target});
                    throw;
                }
                if(issued){
                    journal.policy({basis.seq,basis.mapped,request,produced,arrived,clock.last_sent,2,basis.q,target});
                    if(stats.accepted==1)std::cout<<"静止 Teleop 已接管并锚定双手。等待 A 提示，H 锁定保持，X 阻尼退出。"<<std::endl;
                }else{
                    journal.policy({basis.seq,basis.mapped,request,produced,arrived,now(),1,basis.q,target});
                    check(active,"initial_proposal_unavailable");
                    worker.policy.discard_unissued(basis.seq);
                    clock.drop_late(reply,stats.accepted);
                }
#endif
                pending=false;available=false;
            }
            if(pending)check(t-request<warmup_timeout,"policy_worker_timeout");
#ifdef NO_TX
            if(t>=end && !pending)break;
#else
            if(active && !available && clock.hold_due(now()) && s.seq>last_state && s.good(now(),reserve))
                send(last,s,s,true);
#endif
            // Prefer a newly paired input after holds and completed inferences.
            // Never replace the hand timestamps of an existing proposal.
            if(!pending && now()>=clock.next_sample && bus.rx.announced.load()>s.seq)
                s=current();
            const Ns request_at=now();
            const bool due=!pending && request_at>=clock.next_sample && s.seq>prior_seq;
            const bool fresh=FeedbackBudget::can_start(s,request_at);
            if(due && !fresh && s.good(request_at,reserve) && !stats.hand_wait_start){
                stats.hand_wait_start=request_at;++stats.hand_waits;
            }
            if(due && fresh){
                if(stats.hand_wait_start){
                    stats.max_hand_wait=std::max(stats.max_hand_wait,request_at-stats.hand_wait_start);
                    stats.hand_wait_start=0;
                }
                basis=s;prior_seq=s.seq;request=request_at;
                clock.request(basis,request);
#ifdef RSI3_INIT
                entry.stage(worker.policy.view,basis);
#endif
                if(!stats.requests){
                    stats.first_sample=basis.mapped;stats.first_request=now();
                }
                worker.request(basis);pending=true;++stats.requests;
            }
            std::this_thread::sleep_for(90us);
        }
#ifdef NO_TX
        stats.supply_gap=std::max(stats.supply_gap,now()-stats.last_timely);
        check(stats.timely && stats.supply_gap<3*period,"policy_supply_gap");
        stats.reason="native_idle_read_only_complete";
#endif
    }
};
} // namespace station

int main(int argc,char** argv)try{
    using namespace station;
#ifdef RSI3_INIT
    check(argc==6,"private_teleop_invocation");
#else
    check(argc==6,"private_invocation");
#endif
#ifdef NO_TX
    check(std::string_view(argv[1])=="--listen","listen_only");
#else
    check((std::string_view(argv[1])=="--rig" || std::string_view(argv[1])=="--standby") &&
          isatty(0) && isatty(1) && tcgetpgrp(0)==getpgrp(),"rig_only");
#endif
    lock_identity(std::stoi(argv[2]),OPERATOR_LOCK);
    lock_identity(std::stoi(argv[3]),GPU_LOCK);
    check(getenv("CUDA_VISIBLE_DEVICES") && std::string_view(getenv("CUDA_VISIBLE_DEVICES"))==GPU_ID,
          "controller_gpu_mismatch");
    fs::path out=fs::canonical(argv[5]);
    check(out.parent_path()==fs::canonical(STORE) && out.filename().string().starts_with("chair3-preflight-")
          && !fs::exists(out/"native.json") && !fs::exists(out/"writes.bin") && !fs::exists(out/"policy.bin"),
          "fresh_directory_required");
#ifndef NO_TX
    const auto pending=out.parent_path()/"g0001-owner-unreconciled";
    std::string expected;
    if(std::string_view(argv[1])=="--standby")
        check(!fs::is_symlink(pending) && !fs::exists(pending),"unresolved_owner");
    else check(!fs::is_symlink(pending) && fs::is_regular_file(pending) &&
               bool(std::getline(std::ifstream(pending),expected)) && expected==out.string(),"missing_owner_intent");
#endif
    for(int sig:{SIGINT,SIGTERM,SIGHUP,SIGTSTP,SIGQUIT})signal(sig,interrupt);
    signal(SIGPIPE,SIG_IGN);
    check(!prctl(PR_SET_PDEATHSIG,SIGTERM) && getppid()!=1,"parent_lost");
    Stats stats;
    stats.standby=std::string_view(argv[1])=="--standby";
    int rc=3;
    try{
        Journal journal(out);
        hardware();
        CpuScope input_cpu({16,17});
        Bus bus(std::stoi(argv[4]));
        input_cpu.restore();
        // Drain VIO and LowState throughout engine construction. A cold GPU
        // startup must never leave a queue of old poses in the SSH pipe.
        Inference worker;
        Session session(bus,worker,stats,journal);
#ifdef RSI3_INIT
        session.entry.open(out);
#endif
        try{
            session.run(out);
#ifdef NO_TX
            rc=0;
#else
            if(stats.standby && stats.reason=="native_standby_no_authority")rc=0;
#endif
        }catch(const std::exception& error){
            stats.reason=error.what();
            {std::lock_guard g(bus.rx.mu);stats.snapshot(bus.rx.latest,now());}
#ifndef NO_TX
            try{session.damp();}
            catch(const std::exception& fault){
                stats.damping_error=fault.what();stats.reason+="_damping_unconfirmed";
            }
            catch(...){stats.damping_error="unknown";stats.reason+="_damping_unconfirmed";}
            if(stats.reason=="operator_exit" && !stats.unknown && stats.damped==20)rc=0;
#endif
        }
        stats.end=now();
        worker.stop();
        stats.first_worker_begin=worker.first_worker_begin;
        stats.first_worker_end=worker.first_worker_end;
        if(stats.warm_count){
            std::cout<<"预热完成 "<<stats.warm_count<<" 次，最近耗时 "<<stats.warm_last/1e6
                     <<" ms，按键后等待预热结束 "<<stats.warm_drain/1e6<<" ms。"<<std::endl;
            if(stats.first_request){
                std::cout<<"S 到首拍请求 "<<(stats.first_request-stats.first_key)/1e6<<" ms";
                if(stats.first_worker_begin)std::cout<<"，排队 "<<(stats.first_worker_begin-stats.first_request)/1e6<<" ms";
                if(stats.first_worker_end)std::cout<<"，计算 "<<(stats.first_worker_end-stats.first_worker_begin)/1e6<<" ms";
                if(stats.first_received)std::cout<<"，宿主收包 "<<(stats.first_received-stats.first_worker_end)/1e6<<" ms";
                std::cout<<std::endl;
            }
        }
#ifdef RSI3_INIT
        session.entry.close(worker.policy.view);
#endif
        stats.history=worker.policy.commits;
        stats.clipped=worker.policy.clipped;
        stats.tilt_peak=session.guard.peak_tilt*180./M_PI;
        stats.effort=session.guard.peak_effort;
        {std::lock_guard g(bus.rx.mu);
         stats.rx_gaps=bus.rx.body_gaps.load();stats.source_gaps=bus.rx.body_source_gaps;
         std::ofstream status(out/"feedback.json");
         status<<"{\"body\":"<<bus.rx.previous<<",\"left\":"<<bus.rx.hand_packets[0]
               <<",\"right\":"<<bus.rx.hand_packets[1]<<",\"vio\":"<<bus.rx.vio.count
               <<",\"vio_source_gap_ns\":"<<bus.rx.vio.max_source_gap
               <<",\"vio_receive_gap_ns\":"<<bus.rx.vio.max_receive_gap
               <<",\"vio_startup_resets\":"<<bus.rx.vio.gap_resets
               <<",\"vio_startup_stale_drops\":"<<bus.rx.vio.stale_drops
               <<",\"vio_startup_projection_drops\":"<<bus.rx.vio.projection_drops
               <<",\"vio_repeated\":"<<bus.rx.vio.repeats
               <<",\"vio_consecutive\":"<<bus.rx.vio.streak
               <<",\"vio_anchor_body_seq\":"<<bus.rx.vio.anchor_seq
               <<",\"vio_anchor_stamp_ns\":"<<bus.rx.vio.anchor_stamp
               <<",\"vio_aligned\":"<<std::boolalpha<<bus.rx.vio.commissioned<<"}\n";}
        journal.finish();
        stats.timing(out);
        {
            std::array<Sample,256> tail{};
            Ns count;
            {std::lock_guard l(bus.rx.mu);tail=bus.rx.recent;count=bus.rx.previous;}
            std::ofstream f(out/"feedback-tail.csv");
            f<<"seq,body_ns,body_rx_ns,ready_ns,left_ns,right_ns,left_rx_ns,right_rx_ns,"
               "left_seq,right_seq,vio_ns,source_gap_epoch,rx_gap_epoch\n";
            for(auto k=std::max<Ns>(1,count-Ns(tail.size())+1);k<=count;++k){
                const auto& x=tail[k%tail.size()];
                if(x.seq==k)f<<x.seq<<','<<x.mapped<<','<<x.arrival<<','<<x.ready<<','
                  <<x.hand[0]<<','<<x.hand[1]<<','<<x.hand_rx[0]<<','<<x.hand_rx[1]<<','
                  <<x.hand_seq[0]<<','<<x.hand_seq[1]<<','<<x.pose<<','<<x.source_gap_epoch<<','<<x.gap_epoch<<'\n';
            }
            f.close();check(bool(f),"feedback_tail_failed");
        }
        check(stats.history==stats.accepted,"native_history_mismatch");
    }catch(const std::exception& error){
        stats.reason=error.what();rc=3;
    }
    stats.save(out);
    std::cout<<"Metatron Teleop "<<stats.reason<<"，推理返回 "<<stats.replies<<"，及时 "<<stats.timely
             <<"，实际接受 "<<stats.accepted<<"，额外保持 "<<stats.hold<<"，阻尼 "<<stats.damped<<std::endl;
    return rc;
}catch(const std::exception& e){std::cerr<<"S0 "<<e.what()<<std::endl;return 3;}
