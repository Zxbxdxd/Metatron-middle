#pragma once
#include "sensors.hpp"
namespace field {
#include "gains.hpp"
constexpr int preflight_count=2400;
constexpr int observed_minimum=2305; // historical listener benchmark, not a rig admission threshold
constexpr Ns warmup_timeout=250*ms;
constexpr Ns handover_valid=5*1000*ms;
struct Position{Row q{},kp{},kd{};};
struct Batch{
    Ns seq=0,phase=0,index=0,length=0,nonce=0,expires=0;
    std::array<Position,8> sample{};
    Hands hand{};
};
struct Ack{
    Ns seq=0,accepted=0,hands=0,fault=0;
    std::array<std::array<float,87>,8> wires{};
};
static_assert(sizeof(Batch)==8*(6+8*87+12));
static_assert(sizeof(Ack)==32+8*87*4);
constexpr Ns DRY=1,ACTOR=2,HOLD=4,TAKE_VIEW=8,CAN_GRIP=16,GIVEN=32,LOAD=64,ALIGN=128;
constexpr Ns PREFETCH=256;
constexpr Ns STANDBY=512; // pre-S only, distinct from a live ACTOR request
constexpr Ns SURVEY=8192; // live feedback, isolated first proposal, no ACK
// No extrapolation: enable a look-ahead only once the unchanged endpoint
// has returned, with only bit-identical PD rows remaining in this batch.
inline bool constant_tail(const Batch& batch, const Ack& ack){
    if(ack.fault || ack.seq!=batch.seq || ack.accepted<4 || ack.accepted>=8)return false;
    const auto& end=batch.sample.back();
    for(int k=ack.accepted-1;k<8;k++){
        const auto& item=batch.sample[k];
        if(item.q!=end.q||item.kp!=end.kp||item.kd!=end.kd)return false;
    }
    for(int j=0;j<29;j++){
        const auto& row=ack.wires[ack.accepted-1];
        if(float(end.q[j])!=row[j]||float(end.kp[j])!=row[29+j]||float(end.kd[j])!=row[58+j])return false;
    }
    return true;
}
struct Checks{
    Projection k;
    Row low{},high{};
    double peak_step=0,peak_effort=0,peak_tilt=0,peak_drift=0;
    std::array<Vec,2> feet{};
    bool anchored=false;
    Checks(){
        for(int i=0;i<29;i++){
            int j=k.m->actuator_trnid[2*i];
            const auto* name=mj_id2name(k.m,mjOBJ_JOINT,j);
            check(name && std::string_view(name)==labels[i],"wrong_axis_name");
            low[i]=k.m->jnt_range[2*j];high[i]=k.m->jnt_range[2*j+1];
        }
    }
    void observe(const Sample& f,bool entry,bool fixed=false){
        k.fk(f,f.q);
        for(int b:{1,16}){
            double angle=std::acos(std::clamp(k.d->xmat[b*9+8],-1.,1.));
            peak_tilt=std::max(angle,peak_tilt);
        }
        for(int j=0;j<29;j++){
            check(std::isfinite(f.q[j]) && std::isfinite(f.dq[j]) &&
                  std::abs(f.tau[j])<=Effort[j],"real_effort_or_state");
            if(entry)check(std::abs(f.dq[j])<=.2,"moving_at_handoff");
        }
        if(entry)check(std::hypot(f.imu[4],f.imu[5],f.imu[6])<.4 &&
            std::hypot(f.velocity[0],f.velocity[1])<.15,"moving_root");
        if(!fixed)return;
        for(int s:{0,1}){
            Vec world{};
            for(int j=0;j<3;++j)world[j]=f.root[j]+k.d->xpos[(s?13:7)*3+j];
            if(!anchored)feet[s]=world;
            double delta=mju_dist3(world.data(),feet[s].data());
            peak_drift=std::max(peak_drift,delta);
            check(delta<.035,"stationary_foot_drift");
        }
        anchored=true;
    }
    void effort(const Position& p,const Sample& f){
        for(int j=0;j<29;j++){
            double r=std::abs(float(p.kp[j])*(float(p.q[j])-f.q[j])-float(p.kd[j])*f.dq[j]);
            check(r<=Effort[j],"measured_effort_guard");
            peak_effort=std::max(peak_effort,r/Effort[j]);
        }
    }
    void verify(const Batch& b,const Sample& f,const Position* prior,bool allow_hands,
                const Hands* digits,bool frozen){
        check(b.seq==f.seq && b.phase>=0 && b.phase<=5,"proposal_identity");
        check(!b.phase||allow_hands,"rig_has_no_hand_authority");
        if(!b.phase)check(b.index==0 && b.length==0 && b.nonce==0 && b.expires==0,"unexpected_hold_plan");
        Row last=prior?prior->q:f.q;
        for(int i=0;i<8;++i){
            const auto& x=b.sample[i];
            check(finite(x.q) && finite(x.kp) && finite(x.kd),"bad_target");
            for(int j=0;j<29;++j){
                check(float(x.kp[j])==float(Kp[j]) && float(x.kd[j])==float(Kd[j]) &&
                     x.kp[j]>0 && x.kp[j]<=200 && x.kd[j]>0 && x.kd[j]<=30,
                     "non_native_gain");
                if(!(std::abs(x.q[j])<=5 && x.q[j]>=low[j]-1e-5 && x.q[j]<=high[j]+1e-5)){
                    throw std::runtime_error(std::string("angle_range ")+labels[j]+
                        " row="+std::to_string(i+1)+" value="+std::to_string(x.q[j])+
                        " min="+std::to_string(low[j])+" max="+std::to_string(high[j]));
                }
                const double step=std::abs(x.q[j]-last[j]);
                if(i<2)check(step==0.,"native_latency_mismatch");
                peak_step=std::max(peak_step,step);
                check(step<=((b.phase&&j>=15)?.028001:.20),"joint_step");
            }
            effort(x,f);
            k.fk(f,x.q);
            last=x.q;
        }
        for(int j=0;j<12;++j){
            const double val=b.hand[j];
            check(val>=0. && val<=1.,"hand_range");
            if(!b.phase)check(val==0.,"unexpected_hand_payload");
            else {
                const double old=digits?(*digits)[j]:f.fingers[j];
                check(std::abs(val-old)<=(digits?.051:.08),"finger_discontinuity");
                if(frozen)check(digits && old==val,"fingers_changed_after_H");
            }
        }
    }
};
inline Low encode(const Position& p,int mode,bool damping=false){
    check(mode>=0 && mode<=255,"wrong_lowcmd_mode");
    Low message{};
    message.mode_machine(uint8_t(mode));message.mode_pr(0);
    for(size_t j=0;j<message.motor_cmd().size();++j){
        auto& x=message.motor_cmd()[j];
        x.mode(j<29?1:0);x.q(0);x.dq(0);x.tau(0);x.kp(0);x.kd(0);
        if(j>=29)continue;
        if(damping)x.kd(8.f);
        else{x.q(p.q[j]);x.kp(p.kp[j]);x.kd(p.kd[j]);}
    }
    message.crc(checksum(message));return message;
}
inline Hand glove(const Hands& h,int side){
    Hand m{};
    m.cmds().resize(6);
    for(int j=0;j<6;j++){
        auto& x=m.cmds()[j];
        double v=h[side*6+j];
        check(v>=0 && v<=1,"finger_range");
        x.mode(0);x.q(v);x.dq(.2f);x.kp(0);x.kd(0);x.tau(0);
    }
    return m;
}
inline void copy_wire(Ack& a,const Low& m){
    check(a.accepted<8,"too_many_packets");
    auto& p=a.wires[a.accepted++];
    for(int i=0;i<29;i++){
        const auto& j=m.motor_cmd()[i];
        p[i]=j.q();p[29+i]=j.kp();p[58+i]=j.kd();
    }
}

// A dry grid is a diagnostic. A motor command additionally needs an actual
// new LowState. For the suspended rig only, the next release is the later
// of the physical spacing bound and that sample's original ready timestamp.
// The input's own age and all hard stops are independent of that timestamp.
inline Ns rig_cutoff(Ns earliest,const Sample& s){
    return std::min({earliest+hardware_age,std::max(earliest,s.ready)+slot,s.mapped+slot,
                     std::min(s.hand[0],s.hand[1])+hand_limit,s.pose+pose_limit});
}
struct Schedule{
    Sample missed_input{};
    Ns wake_ns=0,decision_ns=0;
    Ns seen=0,qualified=0,late=0,stale=0,mapped_max=0,max_wake=0,last=0,used=0;
    Ns strict=0,last_tick=-1,deferred=0,max_separation=0,first_used=0;
    bool observed()const{
        return seen==preflight_count && qualified>=observed_minimum &&
            strict==qualified && seen==qualified+late+stale;
    }
    std::vector<std::array<Ns,11>> times;
    Schedule(){times.reserve(preflight_count);}
    Sample take(Bus& bus,Ns due,bool dry,bool paced=false,Ns stop=INT64_MAX){
        // Establish a finite wait *before* looking at any candidate. Never
        // carry a missed instruction into a second wait, even in rig mode.
        const Ns until=std::min(stop,due+(paced?hardware_age:slot));
        wait_until(due);
        const auto first=now();
        wake_ns=first;
        max_wake=std::max(max_wake,first-due);
        ++seen;
        auto candidate=last;
        for(;;){
            const auto f=bus.rx.paced(candidate,until-reserve);
            const auto t=now();
            auto record=[&](Ns code){
                decision_ns=t;
                if(code)missed_input=f;
                if(times.size()<times.capacity())times.push_back({due,first,t,code,last,f.seq,
                    f.tick,f.mapped,f.arrival,f.ready,::sched_getcpu()});
            };
            if(t+reserve>=until){
                record(first+reserve>=due+slot?1:2);
                if(first+reserve>=due+slot)++late;else ++stale;
                check(dry,paced?"rig_release_deadline":"missed_fresh_slot");
                return {};
            }
            // Use the newest measurement for an unconsumed tick, at most
            // once. A second packet on that tick cannot fill another slot.
            if(f.seq>last && f.tick!=last_tick && f.good(t,reserve) && t+reserve-f.mapped<slot &&
               (!paced || t+reserve<rig_cutoff(due,f))){
                record(0);
                if(t+reserve-f.mapped<slot)++strict;
                mapped_max=std::max(mapped_max,t-f.mapped);
                if(t+reserve>=due+slot)++deferred;
                if(used)max_separation=std::max(max_separation,t-used);
                if(!first_used)first_used=t;
                last=f.seq;last_tick=f.tick;used=t;++qualified;
                return f;
            }
            candidate=std::max(last,f.seq);
        }
    }
};
inline int selfcheck(){
    Schedule diagnostic;
    diagnostic.seen=preflight_count;
    diagnostic.strict=diagnostic.qualified=observed_minimum;
    diagnostic.late=65;diagnostic.stale=30;
    check(diagnostic.observed(),"observation_minimum");
    diagnostic.strict--;diagnostic.qualified--;diagnostic.stale++;
    check(!diagnostic.observed(),"observation_below_minimum");
    Checks g;
    Sample s;
    s.seq=1;s.imu[0]=1.;
    Batch b;b.seq=s.seq;
    for(auto& x:b.sample)x={s.q,Kp,Kd};
    for(int j=0;j<29;j++){
        s.q[j]=std::clamp(0.,g.low[j],g.high[j]);
        for(auto& x:b.sample)x.q[j]=s.q[j];
    }
    auto refuse=[&](const char* why,auto fn){
        try{fn();}catch(const std::exception& e){if(std::string(e.what())==why)return;throw;}
        throw std::runtime_error("missed interlock");
    };
    g.verify(b,s,nullptr,false,nullptr,false);
    Pose anchor{};anchor.p={-.10,.025,1.03};anchor.quat[0]=1.;
    g.k.d->qpos[0]=12;g.k.d->qpos[1]=-25;g.k.d->qpos[2]=3;
    g.k.anchor(s,anchor);g.k.place(s,anchor);
    check(std::abs(s.root[0])+std::abs(s.root[1])<1e-12 && s.root[2]>.5 &&
          s.root[2]<1.1 && mju_norm3(g.k.d->qpos)==0,"relative_pelvis_origin");
    mj_fwdPosition(g.k.m,g.k.d);
    double lowest=INFINITY;
    for(auto j:g.k.soles)
        lowest=std::min(lowest,g.k.d->geom_xpos[3*j+2]-g.k.m->geom_size[3*j]);
    check(std::abs(lowest+s.root[2])<1e-9,"sole_z_inconsistency");
    anchor.p[2]+=.02;
    g.k.place(s,anchor);
    check(std::abs(lowest+s.root[2]-.02)<1e-9,"VIO_delta_reference");
    b.sample[0].kp[0]+=.25;
    refuse("non_native_gain",[&]{g.verify(b,s,nullptr,false,nullptr,false);});
    b.sample[0].kp=Kp;b.sample[2].q[15]+=.201;
    refuse("joint_step",[&]{g.verify(b,s,nullptr,false,nullptr,false);});
    b.sample[2].q=s.q;b.phase=1;
    refuse("rig_has_no_hand_authority",[&]{g.verify(b,s,nullptr,false,nullptr,false);});
    b.phase=0;
    Low msg=encode(b.sample[7],5);
    check(msg.crc()==checksum(msg) && msg.mode_machine()==5,"crc");
    for(size_t i=0;i<msg.motor_cmd().size();++i){
        const auto& j=msg.motor_cmd()[i];
        check(!j.dq()&&!j.tau()&&j.mode()==(i<29) && (i<29||(!j.q()&&!j.kp()&&!j.kd())),"packet");
    }
    auto damp=encode({},5,true);
    check(damp.motor_cmd()[28].kd()==8 && !damp.motor_cmd()[28].kp(),"damping");
    auto hand=glove({},0);check(hand.cmds().size()==6,"finger_count");
    Ack prefix{};prefix.seq=b.seq;
    for(int i=0;i<3;++i)copy_wire(prefix,encode(b.sample[i],5));
    check(!constant_tail(b,prefix),"premature_prefetch");
    copy_wire(prefix,encode(b.sample[3],5));
    check(constant_tail(b,prefix),"missing_prefetch");
    b.sample[6].q[25]+=.0001;
    check(!constant_tail(b,prefix),"moving_tail");
    b.sample[6].q[25]=b.sample.back().q[25];prefix.wires[3][20]+=.001f;
    check(!constant_tail(b,prefix),"unconfirmed_endpoint");
    std::cout<<"g0001 native checks passed. No DDS participant.\n";
    return 0;
}
} // namespace field
