#pragma once
#include <axes.hpp>
#include <feedback.hpp>
#include "r2_clock.hpp"
#include <protomotions/deployment/metatron_v1_controller.hpp>
#include <protomotions/deployment/metatron_v1_rest.hpp>
#include <protomotions/deployment/metatron_v1_goals.hpp>
#include <protomotions/deployment/safety.hpp>

// Shared G1 stance. The optional observation reference enters only the task build.
namespace station {
using namespace field;
namespace pd=protomotions::deployment;
namespace mt=pd::metatron_v1;
using Clock=std::chrono::steady_clock;
using Cmd=pd::ActuatorCommand;
#include "s0_frames.hpp"
#ifdef RSI3_INIT
#include "reference.hpp"
#endif

inline pd::SafetySupervisor safety(){
    pd::SafetyLimits l;
    l.max_abs_command=5;
    l.max_abs_stiffness=200;
    l.max_abs_damping=30;
    l.max_cycle_interval=100ms;
    l.repeated_state_grace=60ms;
    return pd::SafetySupervisor(l);
}
inline pd::RobotCapabilities capability(){
    pd::RobotCapabilities c{};
    c.dof_count=29;c.supports_position=true;
    c.has_odometry=c.has_projected_gravity=true;
    return c;
}
inline pd::RobotState state_of(const Sample& s,Projection& geometry,S0Frame& frame){
    // The pelvis gyro is local to the pelvis. The anchor quaternion belongs
    // to the torso. Derive it once from the IMU and the three waist joints.
    geometry.fk(s,s.q);
    auto* d=geometry.d;
    pd::RobotState r;
    r.sequence=s.seq;
    r.timestamp=Clock::time_point(std::chrono::nanoseconds(s.mapped));
    r.dof_position.assign(s.q.begin(),s.q.end());
    r.dof_velocity.assign(s.dq.begin(),s.dq.end());
    r.dof_torque.assign(s.tau.begin(),s.tau.end());
    r.root_position=s.root;
    r.odometry_velocity=s.velocity;
    r.has_anchor_position=r.has_root_kinematics=r.has_odometry=r.has_projected_gravity=true;
    for(int j=0;j<4;j++){
        r.root_orientation_xyzw[j]=s.imu[(j+1)%4];
        r.base_orientation_xyzw[j]=d->xquat[geometry.torso*4+(j+1)%4];
    }
    const auto* rot=d->xmat+geometry.torso*9;
    for(int j=0;j<3;j++){
        r.root_angular_velocity[j]=s.imu[4+j];
        r.projected_gravity[j]=-rot[6+j];
    }
    // Preserve r08 world coordinates. The five-point measurements and
    // task input must share the same torso, not an independent heading reset.
    (void)frame;
    r.base_position=r.root_position;
    for(int j=0;j<3;j++)r.anchor_position[j]=s.root[j]+d->xpos[3*geometry.torso+j];
    Vec omega{};
    mju_mulMatVec3(omega.data(),d->xmat+9*geometry.pelvis,r.root_angular_velocity.data());
    for(int j=12;j<15;j++){
        const int id=geometry.m->actuator_trnid[2*j];
        for(int k=0;k<3;k++)omega[k]+=d->xaxis[3*id+k]*s.dq[j];
    }
    mju_mulMatTVec3(r.base_angular_velocity.data(),rot,omega.data());
    return r;
}

struct Actor {
#ifdef RSI3_INIT
    Reference view;
    Sample measured{};
#endif
    Checks geometry;
    pd::SafetySupervisor gate=safety();
    pd::RobotCapabilities caps=capability();
    mt::FkEngine fk{FK_PLAN,true};


    mt::Engine graph{ROBOT_PLAN,true};
    mt::MetatronController controller;
    std::optional<mt::MetatronController> before; // inert checkpoint, never stepped
    Cmd pending;
    Ns primary=0,commits=0,unissued=0;
    S0Frame frame;

    int clipped=0,tilt_clipped=0;
    Actor(): controller(mt::ActionMap(ActionScale,ActionOffset),
        [this](mt::Inputs& in,const pd::RobotState& state){task_goal(in,state);},
        [this](const mt::Inputs& in){
            return graph.run(in);
        }){
        check(gate.validate_capabilities(caps) && graph.cuda_graph_enabled() &&
              fk.cuda_graph_enabled(),"native_binding");
        // Preserve the deployed native joint-range refiner and raw/action
        // consistency. There is no extra arm, torque or IK branch.
        controller.set_refiner([this](mt::Outputs& out,const pd::RobotState&){
            for(int j=0;j<29;j++){
                const float q=std::clamp(out.action[j],float(geometry.low[j]),float(geometry.high[j]));
                if(q!=out.action[j]){
                    out.action[j]=q;
                    out.raw_action[j]=(q-ActionOffset[j])/ActionScale[j];
                    ++clipped;
                }
            }
        });
        graph.warmup(15);
    }
    void task_goal(mt::Inputs& in,const pd::RobotState& r){
        // The native fall check precedes R1 and FK11 alike.
        const auto reading=mt::reading_from_robot_state(r);
        const auto pose=fk.run(reading);
        check(finite(pose.positions) && finite(pose.rotations),"nonfinite_fk");
        float floor=pose.positions[2];
        for(int j=1;j<33;j++)floor=std::min(floor,pose.positions[3*j+2]);
        const auto* torso=pose.rotations.data()+64;
        check(pose.positions[50]-floor>=.5f && 1.-2.*(torso[0]*torso[0]+torso[1]*torso[1])>=.25,
              "native_fall_detected");
        view.apply(in,commits,measured);
    }
    // Live pre-S only. The throw-away controller never contributes history,
    // a cached anchor, or a motor proposal to the real session.
    void rehearse(const Sample& s){
        check(!primary && !before && !commits && !view.ack && !view.pending &&
              view.kind==Hold && view.fd>=0,"warmup_outside_prestart");
        auto copy=controller;
        auto initial=state_of(s,geometry.k,frame);
        check(copy.start(initial),"preview_start_failed");
        measured=s;
        const auto prior=clipped;
        auto output=copy.step(initial);
        check(view.pending && view.draft.header[0]==s.seq && view.draft.header[1]==Hold &&
              !view.used_cache && output.values.size()==29 && finite(output.values),"preview_reply_failed");
        // The prompt process drops its draft on the next request with
        // ack=0. Clear every local draft field before waking the owner.
        const int channel=view.fd;
        view=Reference{};view.fd=channel;
        measured=Sample{};clipped=prior;
    }
    void start(const Sample& s){
        check(!before && !primary && !commits,"cannot_rearm");
        auto state=state_of(s,geometry.k,frame);
        check(gate.validate_state(state,caps,Clock::now()) && controller.start(state),"native_start");
    }
    Position propose(const Sample& s){
        check(!before && s.seq>primary,"native_pending_or_replay");
        auto state=state_of(s,geometry.k,frame);
        check(gate.validate_state(state,caps,Clock::now()),"native_state");
        primary=s.seq;measured=s;
        before.emplace(controller);
        pending=controller.step(state);
        check(gate.validate_command(pending,caps) && pending.mode==pd::ControlMode::kPosition &&
              pending.stiffness.size()==29 && pending.damping.size()==29 && pending.armature.empty(),
              "native_command");
        Position result{};
        for(int j=0;j<29;j++){
            result.q[j]=pending.values[j];result.kp[j]=pending.stiffness[j];result.kd[j]=pending.damping[j];
            check(float(result.kp[j])==float(Kp[j]) && float(result.kd[j])==float(Kd[j]) &&
                  result.q[j]>=geometry.low[j]-1.e-5 && result.q[j]<=geometry.high[j]+1.e-5,
                  "native_axis_limit_or_gain");
        }
        geometry.effort(result,s);
        // A transient R1 target may briefly ask the torso past the shared
        // native 29.79 deg angle guard while the measured body is safe.
        // Keep the native protection, but clip only the waist target toward
        // the measured waist enough to stay inside that same guard instead
        // of terminating the whole session. The measured FK guard above is
        // unchanged and still stops a real body tilt.
        double torso_deg=0,pelvis_deg=0;
        if(!geometry.k.tilt_ok(s,result.q,&torso_deg,&pelvis_deg)){
            const double cap=tilt*180./M_PI-1.5;
            Row base=result.q;
            for(int j=12;j<=14;++j)base[j]=s.q[j];
            double t0=0,p0=0;
            geometry.k.tilt_ok(s,base,&t0,&p0);
            if(std::max(t0,p0)<=cap){
                double lo=0,hi=1;
                for(int it=0;it<24;++it){
                    const double mid=.5*(lo+hi);
                    Row probe=result.q;
                    for(int j=12;j<=14;++j)probe[j]=s.q[j]+mid*(result.q[j]-s.q[j]);
                    double t=0,p=0;
                    geometry.k.tilt_ok(s,probe,&t,&p);
                    if(std::max(t,p)<=cap)lo=mid; else hi=mid;
                }
                for(int j=12;j<=14;++j){
                    result.q[j]=s.q[j]+lo*(result.q[j]-s.q[j]);
                    pending.values[j]=result.q[j];
                }
                ++tilt_clipped;
                geometry.effort(result,s);
            }
        }
        return result;
    }
    void discard_unissued(Ns seq){
        check(before && seq==primary,"drop_identity");
        controller=std::move(*before);
        view.drop();
        before.reset();++unissued;
    }
#ifndef NO_TX
    void commit(Ns seq,const Low& sent){
        check(before && seq==primary,"commit_identity");
        for(int j=0;j<29;j++){
            const auto& v=sent.motor_cmd()[j];
            check(v.mode()==1 && v.q()==float(pending.values[j]) &&
                  v.kp()==float(pending.stiffness[j]) && v.kd()==float(pending.damping[j]) &&
                  v.dq()==0 && v.tau()==0,"unexpected_native_wire");
        }
        controller.on_command_accepted(pending);
        view.commit(seq);
        before.reset();++commits;
    }
#endif
};

// Only this worker executes the native model. Submissions are acknowledged by
// the owner after a successful return, while the worker is parked.
struct Inference {
    Actor policy;
    std::mutex mu;
    std::condition_variable changed;
    enum State {idle,requested,warming,warmed,done,failed} state=idle;
    Sample input{};
    Position output{};
    Ns finished=0;
    std::exception_ptr failure;
    bool stopping=false;
    std::thread thread;
    Inference():thread([this]{
        CpuScope cpu(cpu_group(2,3));
        std::unique_lock lock(mu);
        for(;;){
            changed.wait(lock,[&]{return stopping||state==requested||state==warming;});
            if(stopping)return;
            const bool preview=state==warming;
            lock.unlock();
            try{
                if(preview)policy.rehearse(input);
                else output=policy.propose(input);
                finished=now();
                lock.lock();
                state=preview?warmed:done;
            }catch(...){
                if(!lock.owns_lock())lock.lock();
                failure=std::current_exception();state=failed;
            }
            if(preview)changed.notify_all();
        }
    }){}
    void stop(){
        if(!thread.joinable())return;
        {std::lock_guard l(mu);stopping=true;}
        changed.notify_one();thread.join();
    }
    ~Inference(){stop();}
    Ns prime(const Sample& s){
        std::unique_lock l(mu);
        check(state==idle && !stopping && !policy.before && !policy.primary &&
              !policy.commits,"invalid_warmup_request");
        if(!s.good(now(),reserve))return -1;
        const Ns begin=now();
        input=s;state=warming;changed.notify_all();
        check(changed.wait_for(l,std::chrono::nanoseconds(warmup_timeout),
                [&]{return state==warmed || state==failed;}),"prestart_worker_timeout");
        if(state==failed)std::rethrow_exception(failure);
        check(!policy.primary && !policy.commits && !policy.view.ack &&
              !policy.view.pending && !policy.before,"prestart_history_changed");
        state=idle;
        return now()-begin;
    }
    void request(const Sample& s){
        {std::lock_guard l(mu);check(state==idle && !stopping && !policy.before,"native_overlap");
         input=s;state=requested;}
        changed.notify_one();
    }
    bool receive(Position& p,Ns& when){
        std::lock_guard l(mu);
        if(state==failed)std::rethrow_exception(failure);
        if(state!=done)return false;
        p=output;when=finished;state=idle;return true;
    }
};
} // namespace station
