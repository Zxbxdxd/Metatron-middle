#include "idle.hpp"
#include "feedback_budget.hpp"
#include <filesystem>
#include "hold_schedule.hpp"
#include "write_observer.hpp"
#include "checked_write.hpp"
#include "handoff_gate.hpp"
#include "owner_io.hpp"
#include <iomanip>
#include <string_view>

namespace station {
namespace fs=std::filesystem;
struct Stats;
extern volatile sig_atomic_t quit;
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
    HandoffGate readiness;
    Ns first_request=0,first_produced=0,first_received=0;
    bool standby=false;
    Ns max_gap=0,max_response=0,max_age=0,max_step_gap=0,source_gaps=0,rx_gaps=0;
    Ns last_timely=0,supply_gap=0;
    double tilt_peak=0,effort=0,change=0,first_delta=0;
    bool unknown=false;
    int clipped=0,tilt_clipped=0;
    Ns finger_returns=0;bool finger_unknown=false;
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
         <<",\"hold_deferrals\":"<<hold_deferrals<<",\"hand_waits\":"<<hand_waits
         <<",\"max_hand_wait_ns\":"<<max_hand_wait
         <<",\"prestart\":{\"probes\":"<<readiness.probes<<",\"late\":"<<readiness.late
         <<",\"peak_ns\":"<<readiness.longest<<",\"unready_polls\":"<<readiness.invalid
         <<",\"max_dq\":"<<readiness.max_speed<<",\"axis\":"<<readiness.axis<<"}"
         <<",\"first_request_ns\":"<<first_request<<",\"first_produced_ns\":"<<first_produced
         <<",\"first_received_ns\":"<<first_received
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
          <<"{\"schema\":\"rsi3-s0-native/1\",\"mode\":\"R1-FK11\",\"dofs\":29,"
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
          <<",\"native_limit_count\":"<<clipped<<",\"target_tilt_clips\":"<<tilt_clipped
          <<",\"finger_writes\":"<<finger_returns<<",\"finger_unknown\":"<<finger_unknown<<",\"physical_acceptance\":null}\n";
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
struct Journal:ReturnLog<> {
    using ReturnLog<>::ReturnLog;
    void policy(const PolicyRow& r){push(r,false);}
    void wire(const Trace& r){push(r,true);}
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
        if(n==1 && (b[0]=='o'||b[0]=='O'))return 'o';
        if(n==1 && (b[0]=='a'||b[0]=='A'))return 'a';
        if(n==1 && (b[0]=='p'||b[0]=='P'))return 'p';
        if(n==1 && (b[0]=='w'||b[0]=='W'))return 'w';
        if(n==1 && (b[0]=='g'||b[0]=='G'))return 'g';
        if(n==1 && (b[0]=='v'||b[0]=='V'))return 'v';
#endif
        return n==1 && (b[0]=='s'||b[0]=='S')?'s':0;
    }
};
#endif

#include "entry_session.hpp"
struct Session {
    Bus& bus;
    Inference& worker;
    Stats& stats;
    Journal& journal;
    Checks guard;
    R2Clock clock;
    InputSchedule inputs;
    HoldSchedule holds;
    WriteObserver calls;
    LinkHealth hardware_status;
    OwnerTiming timing;
    int writer_cpu=-1;
    Ns mode=-1,last_state=0,checked=0,source_epoch=0;
    Sample origin{};
    Position last{};
    bool active=false;
    bool starting_sample=false;
#ifdef RSI3_INIT
    EntrySession entry;
#endif
#ifndef NO_TX
    Console console;
    std::optional<dds::pub::Publisher> pub;
    std::optional<dds::pub::DataWriter<Low>> writer;
#endif
    Session(Bus& b,Inference& w,Stats& m,Journal& j):bus(b),worker(w),stats(m),journal(j){}
    // Store the one original input after the process has stopped writing.
    // The first body write uses a newer safety reading, so writes.bin
    // alone cannot reproduce the starting pose and velocities.
    void save_start(const fs::path& out)const{
        if(!starting_sample || !stats.first_key || stats.standby)return;
        const auto& s=origin;
        std::ofstream f(out/"takeover-sample.json");
        f<<std::setprecision(17)<<"{\"schema\":\"rsi3-takeover-sensor/1\",\"seq\":"<<s.seq
          <<",\"mapped\":"<<s.mapped<<",\"ready\":"<<s.ready<<",\"S_ns\":"<<stats.first_key
          <<",\"left_ns\":"<<s.hand[0]<<",\"right_ns\":"<<s.hand[1]<<",\"pose_ns\":"<<s.pose;
        auto array=[&](const char* name,const auto& a){
            f<<",\""<<name<<"\":[";bool first=true;
            for(double v:a){if(!first)f<<',';first=false;f<<v;}
            f<<']';
        };
        array("root",s.root);array("imu",s.imu);array("q",s.q);array("dq",s.dq);
        array("velocity",s.velocity);array("fingers",s.fingers);array("rates",s.rates);
        f<<",\"measured_load\":null}\n";
        f.close();check(bool(f),"takeover_sensor_record");
    }
    Sample current(){
        check(!quit,"signal");
        if(active)timing.mark(OwnerTiming::ownership,clock.last_sent,last_state);
        bus.ownership();
        const auto t=now();
        if(active)timing.mark(OwnerTiming::links);
        hardware_status.verify(t);
        if(t>=checked){bus.links();checked=t+100*ms;}
        if(active)timing.mark(OwnerTiming::feedback);
        const auto s=bus.rx.get();
        if(active)timing.mark(OwnerTiming::projection,clock.last_sent,s.seq);
        check(s.mode==mode && s.source_gap_epoch==source_epoch,"source_or_mode_changed");
        if(s.seq>last_state)try{guard.observe(s,false);}
        catch(const std::exception& e){
            if(std::string_view(e.what())=="hardware_angle_protection")entry.angle("measured",s,guard.k);
            throw;
        }
        for(int j=0;j<29;++j)stats.change=std::max(stats.change,std::abs(s.q[j]-origin.q[j]));
        if(active)timing.mark(OwnerTiming::other);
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
        guard.observe(s,false);
        guard.effort(output,s);
        try{guard.k.fk(s,output.q);}
        catch(const std::exception& e){
            if(std::string_view(e.what())=="hardware_angle_protection")entry.angle("target",s,guard.k,&output);
            throw;
        }
    }
#ifndef NO_TX
    bool linked(){return writer && writer->publication_matched_status().current_count()>=2;}
    char controls(){
        const char key=console.read_key();
        if(stats.standby)return 0;
#ifdef RSI3_INIT
        entry.key(key);
#endif
        if(key=='x'){
            stats.exit_key=now();throw std::runtime_error(active?"operator_exit":"operator_cancel");
        }
        if(key=='h' && !stats.hold_key){
            check(stats.attempts>0,"operator_cancel");
            stats.hold_key=now();std::cout<<"H 已锁定保持，X 阻尼退出。"<<std::endl;
        }
        return key;
    }
    void require_operator_channel(){
        // No task packet is legal before S. A retired parent cannot arm
        // the station, even if its console window is still visible.
        if(stats.standby)return;
        pollfd channel{entry.fd,POLLIN,0};
        const int count=poll(&channel,1,0);
        check(count==0 && !channel.revents && !entry.cam_failed,"prestart_task_channel_closed");
    }
    Sample wait_start(const fs::path& out){
        // No claim, service repair or mode switching is hidden in this process.
        auto& opening=entry.opening;
        if(opening.enabled){
            check(!stats.standby && !active && !stats.attempts && !stats.first_key &&
                  !stats.prompt && !entry.frozen && !bus.gl.registered && !bus.gr.registered,
                  "opening_only_before_S");
            const Ns until=now()+15'000*ms;
            std::cout<<"正在连续读取双手。请保持独立承托和净空，只有需要时才张手。X 取消。"<<std::endl;
            while(!opening.verified && !opening.drive_needed){
                controls();
                require_operator_channel();
                check(now()<until,"opening_probe_timeout");
                const auto s=current();
                if(!HandoffGate::still(s))++opening.body_motion_advisories;
                // Field policy: body-motion numbers are recorded, not a veto.
                // The hand sample itself must still be fresh (s.good inside).
                opening.inspect(s,now(),true);
                std::this_thread::sleep_for(1ms);
            }
            if(opening.already_open)
                std::cout<<(entry.opening.enabled && opening.already_open && opening.allow_rest &&
                            !opening.drive_needed && !opening.retained_channel && !entry.to_view ?
                            "双手反馈接近张开；将发送一次自然伸直保持指令（零位目标，不做硬性数值否决）。仍未接管本体。" :
                            "双手已连续张开，跳过复位，手指写入 0 次。仍未接管本体。")<<std::endl;
            if(opening.retained_channel)
                std::cout<<(opening.retained_channel==6?"左":"右")
                         <<"小指稳定自然弯曲，保留实测指形。复位写入 0 次，尚未接管。"<<std::endl;
        }
        const bool straighten=!stats.standby && entry.opening.enabled && opening.already_open &&
            opening.allow_rest && !opening.drive_needed && !opening.retained_channel && !entry.to_view;
        const bool require_hands=!stats.standby &&
            ((!entry.to_view || opening.drive_needed) || straighten);
        pub.emplace(bus.dp);
        writer.emplace(*pub,bus.body.topic,pub->default_datawriter_qos()
                <<Reliability::Reliable(dds::core::Duration::from_millisecs(1))<<History::KeepLast(1));
        bus.body.own=writer->instance_handle();
        if(!stats.standby){
            if(!require_hands)check(!bus.gl.registered && !bus.gr.registered,"hand_controller_present");
            else entry.readers(bus,*pub);
        }
        const Ns limit=now()+4*1000*ms;
        while(!linked()||(require_hands&&!entry.linked())||
              bus.body.reader.subscription_matched_status().current_count()<bus.body.registered+1){
            controls();check(now()<limit,"body_consumer_unavailable");std::this_thread::sleep_for(5ms);
        }
        if(straighten){
            const auto until=now()+5'000*ms;
            bool sent=false;
            while(!sent){
                controls();require_operator_channel();
                check(now()<until && linked() && entry.linked(),"straighten_links_or_time");
                auto s=current();
                if(s.good(now(),reserve) && HandoffGate::still(s)){
                    bus.links();bus.ownership();
                    entry.send_straighten(s,bus);
                    std::cout<<"已发送双手自然伸直保持指令（零位目标，不对实测值做硬性否决）。"<<std::endl;
                    sent=true;
                }else std::this_thread::sleep_for(1ms);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        auto& gate=stats.readiness;
        if(opening.drive_needed){
            check(!stats.standby && !active && !stats.attempts && !stats.first_key &&
                  !stats.prompt && !entry.frozen,"opening_only_before_S");
            const auto until=now()+15'000*ms;
            if(opening.passive_during_drive)
                std::cout<<(opening.passive_during_drive==6?"左":"右")
                         <<"小指按实测指形保持，其他指轴张开。两侧均会收到完整指令。"<<std::endl;
            std::cout<<"仅复位双手。保持独立承托与净空，手指即将张开。X 取消。身体未接管。"<<std::endl;
            HandoffGate hands;
            bool noted=false;
            while(!entry.opening.verified && !entry.opening.incomplete){
                controls();
                require_operator_channel();
                check(now()<until && linked() && entry.linked(),"opening_links_or_time");
                auto s=current();
                if(!entry.opening.started){
                    const bool body_still=HandoffGate::still(s);
                    if(!body_still)++entry.opening.body_motion_advisories;
                    if(!hands.observe(s,now()) && body_still){std::this_thread::sleep_for(1ms);continue;}
                    guard.observe(s,true);
                    if(!noted){
                        hardware();bus.links();bus.ownership();
                        check(!fs::exists(out/"open-hands.intent"),"duplicate_hand_open");
                        std::ofstream intent(out/"open-hands.intent");
                        intent<<"--hands-clear "<<now()<<'\n';
                        intent.close();check(bool(intent),"open_intent_failed");
                        noted=true;
                        continue; // reacquire feedback after filesystem I/O
                    }
                    entry.opening.start(s,now());
                }
                if(!HandoffGate::still(s))++entry.opening.body_motion_advisories;
                if(entry.opening.advance(s,now())){
                    controls();
                    check(!active && !stats.first_key && !stats.attempts,"opening_after_takeover");
                    entry.send_open(s,bus);
                }
                std::this_thread::sleep_for(1ms);
            }
            if(opening.incomplete)
                std::cout<<"手指张开未被反馈确认（数值超限已记录），保留当前实测指形，继续等待 S。"<<std::endl;
            else
                std::cout<<(opening.retained_channel?"小指保持、其余指轴张开已确认。":"双侧张开反馈已确认。")
                         <<"仍未接管本体。"<<std::endl;
        }
        if(opening.enabled)
            std::cout<<"请按现场流程切换到双脚承重，独立防跌就位后再按 S。"<<std::endl;
        const auto ready_until=now()+15'000*ms;
        auto readiness=[&](const Sample& s){
            const Ns t=now();
            const bool settled=gate.observe(s,t);
            if(!stats.standby && s.good(t,reserve) && HandoffGate::still(s) &&
                    t>=gate.next_probe && FeedbackBudget::can_start(s,t)){
                if(worker.prime(s)>=0)gate.probed(t,now());
                return false; // never take a key on the pre-warm sample
            }
            return settled && (stats.standby || gate.hot(t));
        };
        std::cout<<"等待连续静止反馈，尚未接管。"<<std::endl;
        for(;;){
            require_operator_channel();
            controls();check(linked(),"subscriber_lost");
            check(now()<ready_until,"prestart_not_settled");
            auto at=current();
            if(readiness(at)){
                guard.observe(at,true);break;
            }
            std::this_thread::sleep_for(1ms);
        }
        stats.matches=writer->publication_matched_status().current_count();
        check(stats.matches>=2,"body_consumer_lost");
        if(stats.standby)std::cout<<"【仅验证待命，S 已禁用，5 秒后自动退出】"<<std::endl;
        else std::cout<<(entry.to_view?"本轮止于第二次 V。P、W、G 禁用。S 后不发手指指令。\n":"")
                   <<"仅限双脚承重、独立防跌、活动区净空，现场监护和独立急停就位。\n"
                   "按 S 由 Metatron R1 接管，29 轴可能突然运动。H 锁定任务。X 表示已重新承托、双手安全交还，确认阻尼退出并撤去主动支撑。"<<std::endl;
        check(tcflush(0,TCIFLUSH)==0,"clear_input");
        stats.prompt=now();
        Ns next_status=stats.prompt;
        for(;;){
            require_operator_channel();
            auto s=current();check(linked(),"subscriber_lost");
            const bool ready=readiness(s);
            const auto input=controls();
            stats.waited=now()-stats.prompt;
            const auto stamp=now();
            if(!stats.standby && input!='s' && stamp>=next_status && s.good(stamp)){
                entry.waiting_for_s(stats.prompt,stamp,s);
                next_status=stamp+10'000*ms;
            }
            if(stats.standby && stats.waited>=5000*ms){
                check(s.good(now()),"standby_feedback_expired");
                return {};
            }
            if(!stats.standby && input=='s'){
                if(entry.opening.enabled)
                    check(opening.ready_for_S(s) && (!require_hands||entry.linked()),"hand_shape_changed_before_S");
                const Ns key=now();
                if(!ready){
                    // A key might have arrived during a synchronous warmup.
                    // Read a new sample now, never carry S across a wait for rest.
                    s=current();
                    if(!gate.observe(s,now()) || !gate.hot(now())){
                        std::cout<<"此刻未停稳或预热未就绪，S 已作废。复核现场并停稳后重新按 S。"<<std::endl;
                        continue;
                    }
                }
                if(!s.good(now(),reserve)||!HandoffGate::still(s)||!gate.hot(now())){
                    std::cout<<"反馈或预热已过期，未接管，请等稳定后重新按 S。"<<std::endl;continue;
                }
                guard.observe(s,true);
                hardware();bus.links();bus.ownership();
                std::ofstream proof(out/"permission.json");
                proof<<"{\"scope\":\"r1_feet\",\"key\":\"S\",\"key_ns\":"<<key<<",\"prompt_ns\":"<<stats.prompt<<"}\n";
                proof.close();check(bool(proof),"permission_evidence");
                do{
                    controls();check(now()-key<hardware_age,"no_new_state_after_key");
                    s=bus.rx.after(s.seq,key+hardware_age);
                }while(s.mapped<key || !s.good(now(),reserve));
                check(s.mode==mode && s.source_gap_epoch==source_epoch && linked(),"handover_drift");
                if(entry.opening.enabled)
                    check(opening.ready_for_S(s) && (!require_hands||entry.linked()),"hand_shape_changed_after_key");
                require_operator_channel();
                guard.observe(s,true);bus.ownership();stats.first_key=key;
                return s;
            }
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
        journal.available();hardware_status.verify(now());
        timing.mark(hold?OwnerTiming::hold:OwnerTiming::dispatch,clock.last_sent,s.seq);
        check(!stats.standby && stats.first_key && s.seq>last_state && s.mode==mode && linked(),"invalid_write");
        if(hold)check(active && stats.accepted && pos.q==last.q && pos.kp==last.kp &&
                      pos.kd==last.kd,"hold_only_confirmed_target");
        validate(pos,s);
        Low msg=encode(pos,int(mode));
        Trace r=make_trace(hold?2:1,hold?stats.accepted:basis.seq,s,msg);
        controls();bus.ownership();
#ifdef RSI3_INIT
        if(!hold && entry.withdrawn(worker.policy.view))return false;
        if(!hold && !entry.before(worker.policy.view,s))return false;
#endif
        const Ns previous=clock.last_sent?clock.last_sent:clock.begin;
        const Ns stop=clock.stop();
        // This is still a zero-dispatch refusal. A hold must also have enough
        // time to finish, and all the ordinary post-write checks still apply.
        if(!FeedbackBudget::can_submit(basis,s,now(),stop)){
            if(hold)++stats.hold_deferrals;else ++stats.reserve_drops;
            return false;
        }
        CallEvent e{};
        e.state=s.seq;e.basis=basis.seq;e.kind=r.kind;
        e.phase=entry.busy?entry.kind:Hold;e.cursor=entry.busy?entry.cursor:-1;
        e.rx_before=bus.rx.announced.load(std::memory_order_acquire);
        const auto first=CallSample::read();
        CallSample end{};
        const auto finish=[&](bool ok){
            if(!e.returned)end=CallSample::read();
            calls.finish(e,first,end,bus.rx.announced.load(std::memory_order_acquire),
                         bus.rx.body_cpu.load(std::memory_order_relaxed),ok);
        };
        try{
            const bool dispatched=CheckedWrite::run(clock.window,basis,s,previous,stop,e,now,
                [&]{return !quit && linked() && hardware_status.current(now()) &&
                          !bus.rx.bad && bus.exclusive && s.source_gap_epoch==source_epoch;},
                [&]{
                    r.begin=e.start;stats.unknown=true;++stats.attempts;
                    stats.final_slack=e.predicted_room;stats.final_begin=e.before_api;
                    stats.final_basis=basis.seq;stats.final_return=0;
                    e.before_api=now();
                    writer->write(msg);
                },[&](Ns t){
                    r.end=t;r.returned=1;stats.final_return=t;++stats.returned;
                    end=CallSample::read();
                },hold);
            if(!dispatched){
                if(hold)++stats.hold_deferrals;else ++stats.reserve_drops;
                return false;
            }
        }catch(...){
            if(r.begin){finish(false);journal.wire(r);}
            throw;
        }
        finish(true);
        journal.wire(r);
        if(clock.last_sent)stats.max_gap=std::max(stats.max_gap,r.end-clock.last_sent);
        else stats.first_return=r.end;
        stats.last_return=r.end;
        last_state=s.seq;
        holds.returned(clock.last_sent,r.end);
        clock.returned(r.end);
        if(hold)++stats.hold;
        else{
            worker.policy.commit(basis.seq,msg);
            if(clock.last_step)stats.max_step_gap=std::max(stats.max_step_gap,r.end-clock.last_step);
            clock.commit();last=pos;stats.accepted=clock.accepted;active=true;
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
        hardware_status.start([]{hardware();});
        timer_setup(true);
        writer_cpu=sched_getcpu();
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
        starting_sample=true;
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
            timing.mark(OwnerTiming::terminal,clock.last_sent,last_state);
            journal.available();
#ifndef NO_TX
            controls();clock.supervise(now());
            check(linked(),"subscriber_lost");
#endif
            auto s=current();
            timing.mark(OwnerTiming::task,clock.last_sent,s.seq);
#ifdef RSI3_INIT
            if(entry.track_palms && !entry.frozen && stats.first_return)
                entry.body_history.ingest(bus.rx,s);
            entry.update(s,stats,worker.policy.view,guard.k);
#endif
            timing.mark(OwnerTiming::inference);
            const Ns t=now();
            if(pending && !available && worker.receive(target,produced)){
                arrived=now();
                if(stats.requests==1){stats.first_produced=produced;stats.first_received=arrived;}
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
                    entry.finish_step(worker.policy.view,basis,s,clock.last_sent,bus);
                    if(stats.accepted==1)std::cout<<"R1 已接管，等待静态初始化和实测停稳。H 锁定，重新承托并交还后 X 退出。"<<std::endl;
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
            timing.mark(OwnerTiming::hold,clock.last_sent,s.seq);
#ifdef NO_TX
            if(t>=end && !pending)break;
#else
            if(active && !available && clock.hold_due(now())){
                // Never rebase a pending policy request. Only an unissued
                // duplicate of the last committed target uses fresh feedback.
                if(bus.rx.announced.load(std::memory_order_acquire)>s.seq)s=current();
                if(holds.ready(clock,s,last_state,now(),!pending && !entry.awaiting_step_readback()))
                    send(last,s,s,true);
            }
#endif
            // Prefer a newly paired input after holds and completed inferences.
            // Never replace the hand timestamps of an existing proposal.
            if(!pending && now()>=clock.next_sample && bus.rx.announced.load()>s.seq)
                s=current();
            const Ns request_at=now();
            timing.mark(OwnerTiming::request,clock.last_sent,s.seq);
            // A fast proposal must not overtake the confirmed body sample
            // of the preceding movement. The approved position stays active,
            // supervised by the same freshness and 180 ms adapter heartbeat limits.
            const bool due=!pending && request_at>=clock.next_sample && s.seq>prior_seq
                            && !entry.awaiting_step_readback();
            const bool fresh=FeedbackBudget::can_start(s,request_at);
            if(due && !fresh && s.good(request_at,reserve) && !stats.hand_wait_start){
                stats.hand_wait_start=request_at;++stats.hand_waits;
            }
            if(due && fresh && inputs.ready(clock,s,request_at)){
                if(stats.hand_wait_start){
                    stats.max_hand_wait=std::max(stats.max_hand_wait,request_at-stats.hand_wait_start);
                    stats.hand_wait_start=0;
                }
                basis=s;prior_seq=s.seq;request=request_at;
                clock.request(basis,request);
#ifdef RSI3_INIT
                entry.stage(worker.policy.view,basis);
#endif
                if(!stats.requests)stats.first_request=request;
                worker.request(basis);pending=true;++stats.requests;
            }
            timing.mark(OwnerTiming::sleep,clock.last_sent,s.seq);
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
    check(argc==9,"private_R1_invocation");
#else
    check(argc==6,"private_invocation");
#endif
#ifdef NO_TX
    check(std::string_view(argv[1])=="--listen","listen_only");
#else
    std::string_view profile(argv[1]);
    const bool auto_open=profile.ends_with("-open");
    if(auto_open)profile.remove_suffix(std::string_view("-open").size());
    const bool measured_entry=profile.ends_with("-measured");
    if(measured_entry)profile.remove_suffix(std::string_view("-measured").size());
    const bool to_view=profile.ends_with("-to-view");
    if(to_view)profile.remove_suffix(std::string_view("-to-view").size());
    check(!measured_entry || (auto_open && (to_view || profile=="--feet-track" ||
                                          profile=="--feet-spread-5-track")),
          "measured_entry_scope");
    check((profile=="--feet" || profile=="--feet-spread-5" ||
           profile=="--feet-track" || profile=="--feet-spread-5-track" ||
           (profile=="--standby" && !to_view && !auto_open)) &&
          isatty(0) && isatty(1) && tcgetpgrp(0)==getpgrp(),"feet_only");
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
        CpuScope input_cpu(cpu_group(11,2));
        Bus bus(std::stoi(argv[4]));
        input_cpu.restore();
        // Drain VIO and LowState throughout engine construction. A cold GPU
        // startup must never leave a queue of old poses in the SSH pipe.
        Inference worker;
        Session session(bus,worker,stats,journal);
#ifdef RSI3_INIT
        session.entry.spread_required=profile.starts_with("--feet-spread-5");
        session.entry.track_palms=profile.ends_with("-track");
        session.entry.to_view=to_view;
        session.entry.opening.enabled=auto_open;
        session.entry.opening.allow_rest=measured_entry;
        session.entry.open(std::stoi(argv[6]),std::stoi(argv[7]),std::stoi(argv[8]),out,bus.rx,worker.policy.view);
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
            session.timing.mark(OwnerTiming::other);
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
        if(stats.requests==1 && !stats.first_produced && worker.finished>=stats.first_request)
            stats.first_produced=worker.finished;
#ifdef RSI3_INIT
        stats.finger_returns=session.entry.returns+session.entry.opening.returned+
                             session.entry.opening.straighten_returned;
        stats.finger_unknown=session.entry.hand_unknown||session.entry.opening.unknown;
        session.entry.close();
#endif
        stats.history=worker.policy.commits;
        stats.clipped=worker.policy.clipped;
        stats.tilt_clipped=worker.policy.tilt_clipped;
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
        session.timing.save(out,session.hardware_status,journal);
        session.save_start(out);
        stats.timing(out);
        session.calls.save(out,session.holds,session.writer_cpu,session.inputs);
        check(session.calls.count==stats.attempts,"body_timing_count");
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
    std::cout<<"Metatron R1/FK11 "<<stats.reason<<"，推理返回 "<<stats.replies<<"，及时 "<<stats.timely
             <<"，实际接受 "<<stats.accepted<<"，额外保持 "<<stats.hold<<"，阻尼 "<<stats.damped<<std::endl;
    return rc;
}catch(const std::exception& e){std::cerr<<"S0 "<<e.what()<<std::endl;return 3;}
