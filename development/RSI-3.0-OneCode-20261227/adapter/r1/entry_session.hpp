#pragma once
#include "exposure_pair.hpp"
#include "fixed_support.hpp"
#include "opening.hpp"
// Foreground owner. Only a live console key can approve a prepared movement.
// All transitions consume a new, matching feedback epoch and a real console key.
struct EntrySession {
    int fd=-1,camera=-1;
    fs::path out;
    std::jthread camera_reader;
    std::atomic<Ns> sent_at=0,shot=0;
    std::atomic<bool> cam_failed=false;
    bool frozen=false,freeze_required=false,started=false,busy=false,waiting=false,post=false;
    bool raised=false,walked=false,gripped=false,requested=false;
    bool spread_required=false,spread_done=false;
    bool track_palms=false,to_view=false;
    Opening opening;
    std::array<FixedSupport,2> supports{};
    FixedSupport::History body_history;
    std::array<TerminalBounds,2> bounds{};
    Ns rejected=0;
    Ns retired_spread=0,retired_seq=0,retired_at=0;
    std::vector<Ns> withdrawn_tokens;
    std::array<Ns,9> start_sequences{};
    struct Difference {
        int axis=-1;
        double joint=0,translation=0,angle=0,finger=0;
        void save(std::ostream& f)const{
            f<<"{\"joint_index\":"<<axis<<",\"joint_rad\":"<<joint
             <<",\"translation_mm\":"<<translation*1000<<",\"imu_delta_rad\":"<<angle
             <<",\"finger_norm\":"<<finger<<"}";
        }
    } retired_delta{},rejection_delta{};
    bool awaiting_step_readback() const { return busy && post && !frozen; }
    Ns approved=0,consent=0,last_sent=0,post_step=0,post_seq=0,post_after=0;
    Header offer{};
    std::array<double,48> basis{};
    Ns kind=0,nonce=0,count=0,cursor=0,deadline=0;
    static constexpr Ns confirm_window=50'000*ms,load_window=5'000*ms;
    std::array<Ns,9> prompts{},expires{};
    Ns retired_prompt=0,retired_expires=0;
    std::array<Ns,9> keys{},counts{};
    std::array<Ns,5> phases{};
    std::array<Ns,3> captures{};
    std::array<Ns,9> permits{};
    std::optional<dds::pub::DataWriter<Hand>> left,right;
    Hands digits{};
    Hand finger[2]{};
    Ns attempts=0,returns=0;
    Ns hold_samples=0,hold_seq=0,first_hold_ns=0,last_hold_ns=0;
    double max_hold_error=0;
    bool hold_warning=false;
    bool have=false,hand_unknown=false;
    const char* fault_source=nullptr;
    Ns fault_seq=0;
    double fault_pelvis=0,fault_torso=0;
    Row fault_q{};
    std::ofstream ledger,history;
    void angle(const char* reason,const Sample& s,const Projection& k,const Position* p=nullptr){
        fault_source=reason;fault_seq=s.seq;
        auto degrees=[&](int i){return std::acos(std::clamp(k.d->xmat[9*i+8],-1.,1.))*180./M_PI;};
        fault_pelvis=degrees(k.pelvis);fault_torso=degrees(k.torso);
        if(p)fault_q=p->q;
    }
    void open(int channel,int shutter,int ref,const fs::path& dir,Feedback& rx,Reference& view){
        fd=channel;camera=shutter;out=dir;
        private_peer(fd,SOCK_SEQPACKET);private_peer(camera,SOCK_SEQPACKET);
        view.connect(ref);
        check(!fs::exists(out/"hands.bin") && !fs::exists(out/"progress.bin"),"ledger_already_exists");
        ledger.open(out/"hands.bin",std::ios::binary);
        history.open(out/"progress.bin",std::ios::binary);
        check(ledger && history,"r1_ledger");
        for(int j=0;j<2;j++)finger[j].cmds().resize(6);
        camera_reader=std::jthread([this,&rx](std::stop_token stop){
            try{
                CpuScope cpu({0,1,2,3});
                Ns last=0;
                while(!stop.stop_requested()){
                    pollfd p{camera,POLLIN,0};
                    int n=poll(&p,1,15);
                    if(n<0 && errno==EINTR)continue;
                    check(n>=0,"camera_poll");
                    if(!n)continue;
                    Header stamps{};
                    auto bytes=recv(camera,stamps.data(),sizeof stamps,MSG_DONTWAIT|MSG_TRUNC);
                    if(!bytes)return;
                    const auto ticket=shot.load(),since=sent_at.load();
                    check(bytes==sizeof stamps && ticket==last+1 && ticket<=3 && since>0,"exposure_order");
                    auto [s,t]=associate(rx,stamps,since,out/("frame-"+std::to_string(ticket)));
                    s.flags=8;
                    check(::send(camera,&s,frame_bytes,MSG_NOSIGNAL|MSG_DONTWAIT)==frame_bytes &&
                          ::send(camera,&t,sizeof t,MSG_NOSIGNAL|MSG_DONTWAIT)==sizeof t,"exposure_reply");
                    ++last;
                }
            }catch(...){
                cam_failed=true;shutdown(camera,SHUT_RDWR);
            }
        });
    }
    void readers(Bus& bus,dds::pub::Publisher& pub){
        check(!to_view||(opening.enabled && opening.drive_needed && !opening.verified),
              "hand_writers_disabled_for_view");
        check(!bus.gl.own && !bus.gr.own && bus.gl.registered==0 && bus.gr.registered==0,"hand_controller_present");
        auto qos=pub.default_datawriter_qos()<<Reliability::Reliable(dds::core::Duration::from_millisecs(1))
                   <<History::KeepLast(1);
        left.emplace(pub,bus.gl.topic,qos); right.emplace(pub,bus.gr.topic,qos);
        bus.gl.own=left->instance_handle(); bus.gr.own=right->instance_handle();
    }
    bool linked(){
        return left && right && left->publication_matched_status().current_count()>=2 &&
            right->publication_matched_status().current_count()>=2;
    }
    void send_open(const Sample& s,Bus& bus){
        check(!started && !busy && !frozen && !shot && !attempts && !returns &&
              opening.enabled && !opening.verified && linked(),"opening_stage");
        for(int i=0;i<12;++i){
            auto& joint=finger[i/6].cmds()[i%6];
            joint.mode(0);joint.q(float(opening.target[i]));joint.dq(.2f);
            joint.kp(0);joint.kd(0);joint.tau(0);
        }
        opening.pair(s,[&]{
            bus.ownership();
            check(!quit && bus.exclusive && !bus.rx.bad && linked() && !frozen,"opening_lost_custody");
        },[&](int side,const Hands&){
            (side?*right:*left).write(finger[side]);
        },[]{return now();});
    }
    bool quiet(const Sample& s)const{
        return s.good(now()) && std::all_of(s.dq.begin(),s.dq.end(),[](double q){return std::abs(q)<=.20;})
            && std::hypot(s.velocity[0],s.velocity[1])<.15 && std::hypot(s.imu[4],s.imu[5],s.imu[6])<.4
            && 1.-2.*(s.imu[1]*s.imu[1]+s.imu[2]*s.imu[2])>std::cos(20*M_PI/180.);
    }
    Difference difference(const Sample& s)const{
        Difference result;
        double dist=0,dot=0;
        for(int j=0;j<29;++j){
            auto delta=std::abs(s.q[j]-basis[j]);
            if(delta>result.joint){result.joint=delta;result.axis=j;}
        }
        for(int j=0;j<3;++j)dist+=std::pow(s.root[j]-basis[j+29],2);
        for(int j=0;j<4;++j)dot+=s.imu[j]*basis[32+j];
        for(int j=0;j<12;++j)result.finger=std::max(result.finger,std::abs(s.fingers[j]-basis[36+j]));
        result.translation=std::sqrt(dist);
        result.angle=2*std::acos(std::clamp(std::abs(dot),0.,1.));
        return result;
    }
    bool unchanged(const Sample& s)const{
        double dist=0,dot=0;
        for(int j=0;j<29;++j)if(std::abs(s.q[j]-basis[j])>.015)return false;
        for(int j=0;j<3;++j)dist+=std::pow(s.root[j]-basis[j+29],2);
        for(int j=0;j<4;++j)dot+=s.imu[j]*basis[32+j];
        for(int j=0;j<12;++j)if(std::abs(s.fingers[j]-basis[36+j])>.08)return false;
        return dist<=.005*.005 && std::abs(dot)>=std::cos(.010);
    }
    void retire_spread(const Sample& s,const Reference& r){
        // Withdraw only an unaccepted O. This is not a new permission:
        // the new preview must arrive with a later sample and another key.
        check(waiting && !busy && !post && !frozen && spread_required &&
              !spread_done && !shot && !raised && !counts[Spread] && !permits[Spread]
              && offer[0]==Spread && offer[1]>0 && offer[5]<s.seq &&
              offer[5]>retired_seq,"cannot_retire_spread");
        retired_spread=offer[1];retired_seq=s.seq;retired_at=now();
        withdrawn_tokens.push_back(retired_spread);
        retired_prompt=prompts[Spread];retired_expires=expires[Spread];
        prompts[Spread]=expires[Spread]=0;
        retired_delta=difference(s);
        waiting=requested=false;
        offer={};
        tell({-2,retired_spread,5,s.seq,0,0},s,r);
        if(!frozen)std::cout<<"站位已变，旧 O 计划作废，尚未外展。继续站立，等新提示再按 O。"<<std::endl;
    }
    void stop(){
        freeze_required|=busy;
        busy=waiting=requested=post=false;
        frozen=true;
        shutdown(fd,SHUT_RDWR);
        shutdown(camera,SHUT_RDWR);
    }
    void key(char input){
        if(input=='h'||input=='x'){stop();return;}
        if(!waiting||frozen)return;
        if((offer[0]==Spread && spread_required && !spread_done && input=='o') ||
           (offer[0]==6 && input=='v') || (offer[0]==Raise && input=='a') ||
           (offer[0]==Compact && input=='p') || (offer[0]==Walk && input=='w') || (offer[0]==Grip && input=='g'))requested=true;
    }
    void tell(Header message,const Sample& s,const Reference& r){
        Sample value=s;value.flags=8;
        iovec parts[]={{message.data(),sizeof message},{&value,frame_bytes},
            {const_cast<double*>(r.committed.anchor.data()),sizeof(Five)},
            {digits.data(),sizeof(Hands)}};
        msghdr a{};a.msg_iov=parts;a.msg_iovlen=4;
        if(sendmsg(fd,&a,MSG_DONTWAIT|MSG_NOSIGNAL)!=ssize_t(sizeof message+frame_bytes+sizeof(Five)+sizeof(Hands)))
            stop();
    }
    void reject(Ns reason,const Sample& s,const Reference& r){
        rejected=reason;
        if((reason==2||reason==5||reason==6||reason==7) && finite(basis))rejection_delta=difference(s);
        tell({-1,offer[1],reason,s.seq,0,0},s,r);
        stop();
        if(reason==8)std::cout<<"双手参考超出本轮确认范围。";
        else if(reason==9)std::cout<<"原地动作期间脚位、躯干或倾角超过预演验收范围。";
        else if(reason==4)std::cout<<"50 秒内未收到有效确认，当前动作未启动。";
        else std::cout<<"计划被拒或已过期。";
        std::cout<<"任务已锁定，核实支撑并确认重新承托及交还后按 X。"<<std::endl;
    }
    void update(const Sample& s,Stats& stats,Reference& r,Projection& posture){
        if(gripped && s.seq>hold_seq && s.hand[0]>last_sent && s.hand[1]>last_sent &&
           s.mapped>=last_sent+50*ms && s.good(now())){
            hold_seq=s.seq;
            if(!hold_samples)first_hold_ns=s.mapped;
            ++hold_samples;last_hold_ns=s.mapped;
            for(int j=0;j<12;++j)
                max_hold_error=std::max(max_hold_error,std::abs(s.fingers[j]-digits[j]));
            if(!hold_warning && (max_hold_error>.15 || !linked())){
                hold_warning=true;
                std::cerr<<"握持反馈偏差或手部链路异常，未确认持稳。保持监护，禁止重试。"<<std::endl;
            }
        }
        if(frozen || !stats.first_return)return;
        if(track_palms)body_history.push(s);
        if(!started){
            if(stats.accepted<150 || !quiet(s))return;
            started=true;
            tell({0,0,0,s.seq,stats.accepted,0},s,r);
        }
        if(cam_failed){stop();return;}
        if(post && track_palms && (kind==Spread || kind==Raise)){
            auto& monitor=supports[kind==Spread?0:1];
            if(monitor.pending_at && now()-monitor.pending_at>=period){
                monitor.reason="planted_shift_unconfirmed";monitor.failed_seq=s.seq;
                reject(9,s,r);return;
            }
        }
        if(post && s.seq>post_seq && s.mapped>post_after && (!gripped || hold_samples) && s.good(now())){
            if(track_palms && (kind==Spread || kind==Raise)){
                auto& monitor=supports[kind==Spread?0:1];
                const auto value=FixedSupport::measured(s,posture,&body_history);
                const auto verdict=monitor.assess(s.seq,value,now());
                if(verdict==FixedSupport::Verdict::wait)return;
                if(verdict==FixedSupport::Verdict::stop){reject(9,s,r);return;}
            }
            post=false;
            tell({kind,nonce,post_step,s.seq,count,post_after},s,r);
            if(!busy)return;
        }
        if(busy||post)return;
        if(!waiting){
            std::array<unsigned char,sizeof(Header)+sizeof(basis)> data{};
            auto n=recv(fd,data.data(),data.size(),MSG_TRUNC|MSG_DONTWAIT);
            if(n<0&&(errno==EAGAIN||errno==EINTR||errno==EWOULDBLOCK))return;
            if(n==0){stop();return;}
            if(n!=sizeof(Header)&&n!=sizeof(data)){reject(1,s,r);return;}
            std::memcpy(&offer,data.data(),sizeof offer);
            if(offer[0]==5 && n==sizeof(Header)){
                // A CPU FK11 window may take hundreds of milliseconds
                // to materialize. Only the signed local R1 hold can
                // service the actor throughout that preparation.
                tell({5,offer[1],0,s.seq,stats.accepted,r.stationary_prompt()?1:0},s,r);return;
            }
            const Ns op=offer[0],epoch=shot.load();
            if(op==6 && n==sizeof(Header) && offer[2]==epoch+1 && (!spread_required || spread_done) &&
               (!to_view || epoch<2) &&
               ((epoch==0&&!raised)||(epoch==1&&raised&&!walked)||(epoch==2&&walked)) && !gripped){
                std::cout<<"确认静止、成像区净空。单按 V 仅采本状态一帧 RGB-D，发送 A4 GPU3。第 "<<epoch+1<<" 帧。"<<std::endl;
            }else if(n==sizeof(data) && offer[1]>0 && offer[2]>0 && offer[2]<=20000 && offer[3]==epoch &&
                   offer[4]>now()+confirm_window && offer[4]<=now()+confirm_window+load_window &&
                   offer[5]>0 && offer[5]<=s.seq &&
                   !gripped && is_motion(op) && !permits[op] && (!to_view||op==Spread||op==Raise) &&
                   ((op==Spread && spread_required && epoch==0 && !spread_done && offer[2]==SpreadTicks &&
                     std::find(withdrawn_tokens.begin(),withdrawn_tokens.end(),offer[1])==withdrawn_tokens.end() &&
                     offer[5]>retired_seq)||
                   (op==Raise&&epoch==1&&!raised)||((op==Walk||op==Compact)&&epoch==2&&raised&&!walked&&
                    (op!=Walk||r.stationary_prompt()))||
                    (op==Grip&&raised&&epoch==(walked?3:2)&&(walked||!permits[Compact])))){
                std::memcpy(&basis,data.data()+sizeof offer,sizeof basis);
                if(!finite(basis)){reject(2,s,r);return;}
                if(!unchanged(s)){
                    if(op==Spread && offer[5]<s.seq){
                        waiting=true;retire_spread(s,r);
                    }else reject(2,s,r);
                    return;
                }
                if(track_palms && (op==Spread || op==Raise))
                    std::cout<<"已选择静止末段双手位置跟踪，参考调整上限 "<<(op==Spread?9:37)<<" mm。";
                if(op==Spread)std::cout<<"站姿外展预演通过。未取景，确认双手空载、双脚承重、两侧全范围净空，无压靠或线缆勾挂。单按 O 按双肩各外展 5° 的参考移动并保持。";
                if(op==Raise)std::cout<<"空手预演通过。双脚可靠承重，双臂空载、轨迹净空，单按 A 抬手入镜。";
                if(op==Compact)std::cout<<"短步前空手收臂预演通过。单按 P 原地收臂，尚不行走。";
                if(op==Walk)std::cout<<"确认前移路线、吊架行程与双脚落点安全，单按 W 只换站一次。";
                if(op==Grip)std::cout<<"确认当前第 "<<epoch<<" 帧椅背位置、双手和夹持区净空。单按 G 执行五段握持，末段持续保持，不自动松手。";
                std::cout<<" 从提示起 50 秒内单按字母确认，无需回车。H 锁定，X 确认交还并退出。"<<std::endl;
                const auto shown=now();
                if(shown+confirm_window>offer[4]){reject(3,s,r);return;}
                prompts[op]=shown;expires[op]=shown+confirm_window;
                offer[4]=expires[op];
            }else{reject(3,s,r);return;}
            waiting=true;requested=false;
            return;
        }
        if(offer[0]!=6 && now()>=offer[4]){reject(4,s,r);return;}
        if(!requested)return;
        requested=false;
        if(offer[0]==Spread && !unchanged(s)){
            retire_spread(s,r);return;
        }
        if(!quiet(s)){
            std::cout<<"尚未停稳，按键已作废。请等停稳后再次确认。";
            if(offer[0]!=6)std::cout<<" 本次还剩约 "<<std::max<Ns>(0,offer[4]-now())/(1000*ms)<<" 秒。";
            std::cout<<std::endl;return;
        }
        if(offer[0]==6){
            waiting=false;
            const auto t=now();sent_at=t;captures[shot.load()]=t;++shot;
            Sample v=s;v.flags=8;
            if(::send(camera,&v,frame_bytes,MSG_DONTWAIT|MSG_NOSIGNAL)!=frame_bytes){stop();return;}
            return;
        }
        if(!unchanged(s)){reject(5,s,r);return;}
        kind=offer[0];nonce=offer[1];count=offer[2];deadline=offer[4];cursor=0;
        if(track_palms && (kind==Spread || kind==Raise)){
            supports[kind==Spread?0:1].start(kind,s.seq,FixedSupport::measured(s,posture,&body_history));
        }
        consent=now();
        if(consent>=deadline){reject(4,s,r);return;}
        waiting=false;busy=true;approved=s.seq;keys[kind]=consent;permits[kind]=nonce;
        if(kind==Spread||kind==Raise){
            // Same sample as FixedSupport::start. This is an origin record,
            // never a commit or a replacement for a post-command readback.
            start_sequences[kind]=s.seq;
            tell({9,nonce,kind,s.seq,count,consent},s,r);
            if(frozen)return;
        }
        std::cout<<"已确认本轮动作，等待新反馈。"<<std::endl;
    }
    void stage(Reference& r,const Sample& b){
        r.kind=Hold;r.nonce=r.index=0;
        if(freeze_required){r.kind=Freeze;return;}
        check(!awaiting_step_readback(),"motion_readback_pending");
        if(!busy || b.seq<=approved || b.mapped<consent)return;
        if(!cursor && (now()>=deadline || !unchanged(b))){
            reject(6,b,r);
            return;
        }
        r.kind=kind;r.nonce=nonce;r.index=cursor;
    }
    bool withdrawn(const Reference& r)const{
        return is_motion(r.kind) && (frozen||!busy||nonce!=r.nonce||cursor!=r.index);
    }
    bool before(const Reference& r,const Sample& latest){
        if(!is_motion(r.kind))return true;
        check(!to_view || r.kind==Spread || r.kind==Raise,"motion_outside_view_scope");
        if(!cursor && (!quiet(latest)||!unchanged(latest)||now()>=deadline)){
            reject(7,latest,r);
            return false;
        }
        if(r.kind==Spread || r.kind==Raise){
            if(r.draft.header[5]!=(track_palms?4:0) ||
               (track_palms && !bounds[kind==Spread?0:1].permits(
                   r.committed.anchor,r.draft.anchor,kind,cursor,count))){
                reject(8,latest,r);return false;
            }
        }
        if(r.kind!=Grip)return true;
        check(linked(),"hand_consumer_lost");
        const auto& p=r.draft;
        const int phase=int(p.header[4]);
        check(phase>=1 && phase<=5 && (phase==1||phases[phase-2]) &&
              (phase==5||!phases[phase]),"grip_order");
        for(int j=0;j<12;++j){
            double x=p.digits[j];
            check(x>=0 && x<=1 && std::abs(x-(have?digits[j]:latest.fingers[j]))<=(have?.051:.08),
                  "finger_jump");
            if(phase==5)check(have && x==digits[j],"secure_release");
            auto& v=finger[j/6].cmds()[j%6];
            v.mode(0);v.q(float(x));v.dq(.2f);v.kp(0);v.kd(0);v.tau(0);
        }
        return true;
    }
    void pair(const Reference& r,const Sample& s,Bus& bus,Ns body_end){
        check(!to_view,"finger_action_disabled_for_view");
        const auto& p=r.committed;
        check(linked() && bus.exclusive && !bus.rx.bad && !frozen,"hand_custody");
        const Ns phase=p.header[4];
        for(int j=0;j<2;j++){
            bus.ownership();
            Ns start=now();
            check(s.good(start) && start-body_end<slot && linked() && !quit,"late_hand_dispatch");
            hand_unknown=true;
            ++attempts;
            std::array<Ns,6> mark{p.header[0],phase,cursor,j,start,0};
            ledger.write(reinterpret_cast<const char*>(&mark),sizeof mark);
            (j?*right:*left).write(finger[j]);
            const Ns end=now();
            ++returns;
            mark[5]=end;ledger.write(reinterpret_cast<const char*>(&mark),sizeof mark);
            check(ledger && end-body_end<slot && s.good(end),"late_hand_return");
            hand_unknown=false;
        }
        digits=p.digits;have=true;++phases[phase-1];
    }
    void finish_step(const Reference& r,const Sample& basis,const Sample& s,Ns when,Bus& bus){
        auto k=r.committed.header[1];
        if(k==Freeze){freeze_required=false;return;}
        if(k==Hold)return;
        check(!frozen && busy && k==kind && r.committed.header[2]==nonce && r.committed.header[3]==cursor,
              "wrong_motion_step");
        if(k==Grip)pair(r,s,bus,when);
        if(track_palms && (k==Spread||k==Raise))
            bounds[k==Spread?0:1].accepted(r.committed.anchor,cursor,count);
        Header line{kind,nonce,cursor,basis.seq,s.seq,when};
        history.write(reinterpret_cast<const char*>(&line),sizeof line);
        check(history && !post,"progress_overrun");
        post=true;post_seq=s.seq;post_after=when;post_step=cursor;
        ++cursor;++counts[kind];last_sent=when;
        if(cursor==count){
            busy=false;
            if(k==Spread)spread_done=true;
            if(k==Raise)raised=true;
            if(k==Walk)walked=true;
            if(k==Grip){gripped=true;check(phases[4]>0,"grip_terminal");}
            std::cout<<"参考已提交，等待实测回读。"<<std::endl;
        }
    }
    void close(){
        camera_reader.request_stop();camera_reader.join();
        ledger.close();history.close();
        check(ledger && history,"task_ledger_close");
        std::ofstream f(out/"task.json");
        auto array=[&](const auto& a){f<<'[';bool first=true;for(auto x:a){if(!first)f<<',';first=false;f<<x;}f<<']';};
        f<<std::boolalpha<<std::setprecision(17)<<"{\"schema\":\"rsi3-r1-field/1\",\"capture_keys_ns\":";
        array(captures);f<<",\"spread_required\":"<<spread_required<<",\"spread_done\":"<<spread_done
            <<",\"startup_open\":";
        opening.save(f);
        f
            <<",\"to_view\":"<<to_view<<",\"hand_writers_created\":"<<bool(left||right)
            <<",\"rejection\":"<<rejected<<",\"rejection_delta\":";
        rejection_delta.save(f);
        f<<",\"withdrawn_tokens\":";array(withdrawn_tokens);
        f<<",\"start_sequences\":";array(start_sequences);
        f<<",\"retired_spread\":"<<retired_spread<<",\"retired_seq\":"<<retired_seq
         <<",\"retired_prompt_ns\":"<<retired_prompt<<",\"retired_deadline_ns\":"<<retired_expires
         <<",\"retired_ns\":"<<retired_at<<",\"retired_delta\":";
        retired_delta.save(f);
        f<<",\"track_palms\":"<<track_palms<<",\"fixed_support\":[";
        supports[0].dump(f);f<<',';supports[1].dump(f);
        f<<"],\"reviewed_terminal\":[";
        bounds[0].dump(f);f<<',';bounds[1].dump(f);
        f<<']'
            <<",\"motion_prompts_ns\":";array(prompts);f<<",\"motion_deadlines_ns\":";array(expires);
        f<<",\"motion_keys_ns\":";array(keys);f<<",\"nonces\":";array(permits);
        f<<",\"counts\":";array(counts);f<<",\"grip_phases\":";array(phases);
        f<<",\"finger_attempts\":"<<attempts<<",\"finger_returns\":"<<returns
         <<",\"finger_unknown\":"<<hand_unknown<<",\"grip_committed\":"<<gripped
         <<",\"hold_samples\":"<<hold_samples<<",\"first_hold_ns\":"<<first_hold_ns
         <<",\"last_hold_ns\":"<<last_hold_ns<<",\"max_normalized_error\":"<<max_hold_error
         <<",\"hold_warning\":"<<hold_warning
         <<",\"physical_acceptance\":null,\"angle_fault\":";
        if(!fault_source)f<<"null";
        else{
            f<<"{\"feedback\":"<<fault_seq<<",\"source\":\""<<fault_source<<"\",\"pelvis_deg\":"<<fault_pelvis
             <<",\"torso_deg\":"<<fault_torso<<",\"waist_rad\":["<<fault_q[12]<<','<<fault_q[13]<<','<<fault_q[14]<<"]}";
        }
        f<<"}\n";f.close();check(bool(f),"task_report");
    }
};

