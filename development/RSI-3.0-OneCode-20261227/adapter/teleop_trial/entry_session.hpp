#pragma once
// The foreground owner is the only source of consent. No queued A, no replay.
struct EntrySession {
    fs::path out;
    Ns key_a=0,first=0,last=0,accepted=0,first_count=0,last_count=0,seen=0;
    Ns total=0,first_basis=0,anchor_basis=0,anchor_time=0;
    bool offered=false,await_a=false,frozen=false,announced=false;
    const char* angle_source=nullptr;
    Ns angle_sequence=0;
    std::array<double,2> rejected_deg{};
    Row rejected_position{};
    rsi3::HandsFrame anchor{},last_frame{};
    std::array<float,2> peak_error{},peak_bias{};
    float peak_slip=0;

    void open(const fs::path& directory){
        out=directory;
        check(!fs::exists(out/"teleop.json") && !fs::is_symlink(out/"teleop.json"),"teleop_evidence_exists");
    }
    void angle_fault(const char* stage,const Sample& s,const Projection& k,const Position* target){
        angle_source=stage;angle_sequence=s.seq;
        int i=0;
        for(int b:{k.pelvis,k.torso})
            rejected_deg[i++]=std::acos(std::clamp(k.d->xmat[9*b+8],-1.,1.))*180./M_PI;
        if(target)rejected_position=target->q;
    }
    void key(char key){
        if(key=='h'||key=='x'){frozen=true;await_a=false;}
        if(key=='a' && offered && !frozen && !key_a)await_a=true;
    }
    static bool still(const Sample& s){
        return s.good(now()) && std::all_of(s.dq.begin(),s.dq.end(),[](double v){return std::abs(v)<=.20;})
            && std::hypot(s.imu[4],s.imu[5],s.imu[6])<.4 && std::hypot(s.velocity[0],s.velocity[1])<.15;
    }
    void update(const Sample& s,Ns first_return){
        if(frozen || !first_return || !anchor_time)return;
        const Ns t=now();
        if(!offered && t-first_return>=1000*ms){
            std::cout<<"官方双臂 IK 已配置。观察是否保持稳定。吊架持续承托全重、双手空载且全程净空时，单按 A 向握椅入镜手位移动一次。"
                       "约 3 秒后保持。左右手标终点分别在直立躯干前约 36 cm，位移取决于起点，实际运动可能更大。"
                       "H 锁定当前进度，X 阻尼退出。"<<std::endl;
            offered=true;
        }
        if(await_a){
            await_a=false;
            if(!still(s)){std::cout<<"当前仍在运动，A 未生效，未排队。"<<std::endl;return;}
            key_a=t;seen=s.seq;
            std::cout<<"已确认 A。在同一 Teleop 中推进双手参考。"<<std::endl;
        }
        if(last && !announced){
            std::cout<<"抬手参考已完成 150 次提交，继续 Teleop 保持。请观察实际手位及躯干。X 阻尼退出。"<<std::endl;
            announced=true;
        }
    }
    void stage(EntryGoal& g,const Sample& basis){
        g.fixed=frozen;
        g.requested=accepted+1;
        if(key_a && !frozen && basis.seq>seen && basis.mapped>=key_a && accepted<EntryGoal::duration)
            ++g.requested;
    }
    bool withdrawn(const EntryGoal& g) const {
        return frozen && !g.fixed && g.requested>accepted+1;
    }
    void commit(EntryGoal& g,Ns when,Ns count,Ns seq){
        const auto& sample=g.hand_task.accepted();
        check(count==total+1 && sample.step==g.requested,"teleop_commit_mismatch");
        total=count;
        if(count==1){
            check(g.requested==1 && !key_a && sample.fraction==0,"movement_at_anchor");
            anchor=sample;anchor_basis=seq;anchor_time=when;
        }
        last_frame=sample;
        for(int i=0;i<2;++i){
            peak_error[i]=std::max(peak_error[i],sample.error[i]);
            peak_bias[i]=std::max(peak_bias[i],sample.bias[i]);
        }
        peak_slip=std::max(peak_slip,sample.slip);
        if(g.requested==accepted+1)return;
        check(key_a>0 && !frozen && g.requested==accepted+2 && when>key_a &&
              accepted<EntryGoal::duration && seq>seen,"teleop_advance_without_A");
        ++accepted;
        if(accepted==1){first=when;first_count=count;first_basis=seq;}
        if(accepted==EntryGoal::duration){last=when;last_count=count;}
    }
    void close(const EntryGoal& g) const {
        using Json=nlohmann::json;
        Json report={{"schema","rsi3-teleop-trial/2"},{"mode","Teleop"},{"switches",0},
             {"source","MetatronTask::set_teleop"},{"arm_ik",true},{"ik",g.ik.receipt()},{"velocity_xy",{0,0}},
             {"finger_commands",0},{"images",0},{"cartesian_input","support_frame_m"},
             {"anchor_ns",anchor_time},{"anchor_basis",anchor_basis},{"key_A_ns",key_a},
             {"committed",total},{"raise_commits",accepted},{"duration",EntryGoal::duration},
             {"torso_marker_m",rsi3::StationaryHands::torso_marker},{"endpoint_m",g.hand_task.endpoint()},
             {"first_raise_commit",first_count},
             {"first_raise_ns",first},{"first_raise_basis",first_basis},{"last_raise_commit",last_count},
             {"last_raise_ns",last},{"physical_acceptance",nullptr},{"angle_fault",nullptr}};
        if(total){
            check(g.hand_task.accepted().step==accepted+1,"teleop_uncommitted_state");
            report["anchor_error_m"]=anchor.error;
            report["anchor_m"]=anchor.start;
            report["last_goal_m"]=last_frame.goal;
            report["last_observed_m"]=last_frame.observed;
            report["last_prompt_m"]=last_frame.prompt;
            report["max_error_m"]=peak_error;
            report["max_prompt_bias_m"]=peak_bias;
            report["max_foot_displacement_m"]=peak_slip;
            report["replants"]=last_frame.replants;
        }
        if(angle_source){
            Json detail={{"source",angle_source},{"feedback_seq",angle_sequence},
                         {"pelvis_torso_deg",rejected_deg},{"threshold_deg",tilt*180./M_PI}};
            if(std::string_view(angle_source)=="target")
                detail["unissued_waist_rad"]={rejected_position[12],rejected_position[13],rejected_position[14]};
            report["angle_fault"]=detail;
        }
        std::ofstream file(out/"teleop.json");
        file<<report.dump(2)<<'\n';
        file.close();check(bool(file),"teleop_report_failed");
    }
};

