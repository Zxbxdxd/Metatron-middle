#pragma once
#include <axes.hpp>
#include <feedback.hpp>
#include "r2_clock.hpp"
#include <protomotions/deployment/metatron_v1_controller.hpp>
#include <protomotions/deployment/metatron_v1_rest.hpp>
#include <protomotions/deployment/metatron_v1_goals.hpp>
#include <protomotions/deployment/safety.hpp>
#ifdef RSI3_INIT
#include "stationary_teleop.hpp"
#include "trial_ik_backend.hpp"
#endif

// Standalone G1 Teleop. No idle fallback, no program or external motion source.
namespace station {
using namespace field;
namespace pd=protomotions::deployment;
namespace mt=pd::metatron_v1;
using Clock=std::chrono::steady_clock;
using Cmd=pd::ActuatorCommand;
#include "s0_frames.hpp"
#ifdef RSI3_INIT
#include "arm_ik.hpp"
#include "entry_goal.hpp"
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
    frame.apply(r);
    Vec omega{};
    mju_mulMatVec3(omega.data(),d->xmat+9*geometry.pelvis,r.root_angular_velocity.data());
    for(int j=12;j<15;j++){
        const int id=geometry.m->actuator_trnid[2*j];
        for(int k=0;k<3;k++)omega[k]+=d->xaxis[3*id+k]*s.dq[j];
    }
    mju_mulMatTVec3(r.base_angular_velocity.data(),rot,omega.data());
    return r;
}

struct TeleopPolicy {
    Checks geometry;
    pd::SafetySupervisor gate=safety();
    pd::RobotCapabilities caps=capability();
    mt::FkEngine fk{FK_PLAN,true};
    mt::RestPose rest=mt::make_rest_pose(fk);
#ifdef RSI3_INIT
    EntryGoal view{fk,rest};
#endif

    mt::Engine graph{ROBOT_PLAN,true};
    mt::MetatronController controller;
    std::optional<mt::MetatronController> before; // inert checkpoint, never stepped
    Cmd pending;
    Ns primary=0,commits=0,unissued=0;
    S0Frame frame;

    int clipped=0;
    TeleopPolicy(): controller(mt::ActionMap(ActionScale,ActionOffset),
        [this](mt::Inputs& in,const pd::RobotState& state){teleop_goal(in,state);},
        [this](const mt::Inputs& in){
#ifdef RSI3_INIT
            check(in.booleans(19)[0] && in.floats(4)[0]==0 && in.floats(4)[1]==0,
                  "stationary_velocity_only");
            check(view.requested>=1 && !in.booleans(12)[0] && !in.booleans(13)[0],
                  "expected_native_teleop");
#endif
            return graph.run(in);
        }){
        check(gate.validate_capabilities(caps) && graph.cuda_graph_enabled() &&
              fk.cuda_graph_enabled(),"native_binding");
        controller.set_refiner([this](mt::Outputs& out,const pd::RobotState& state){
            view.ik.refine(out,state,view.hand_task,geometry.low,geometry.high,clipped);
        });
        graph.warmup(15);
    }
    void teleop_goal(mt::Inputs& in,const pd::RobotState& r){
        // Unchanged stationary targets. The native IK refiner runs after the graph.
        const auto reading=mt::reading_from_robot_state(r);
        const auto pose=fk.run(reading);
        check(finite(pose.positions) && finite(pose.rotations),"nonfinite_fk");
        float floor=pose.positions[2];
        for(int j=1;j<33;j++)floor=std::min(floor,pose.positions[3*j+2]);
        const auto* torso=pose.rotations.data()+64;
        check(pose.positions[50]-floor>=.5f && 1.-2.*(torso[0]*torso[0]+torso[1]*torso[1])>=.25,
              "native_fall_detected");
        view.hand_task.build(int(view.requested),pose,r,in);
    }
    // Execute only on the same inference thread as the first live proposal.
    // The throwaway controller has its own input/history buffers. Its callbacks
    // use our actual engines, candidate task bank and IK, never the writer.
    void preheat(const Sample& s){
        check(!before && !primary && !commits && !frame.ready && !view.hand_task.accepted().step &&
              !view.ik.committed && !view.ik.pending && view.requested==1,"preheat_after_start");
        S0Frame local_frame;
        const auto state=state_of(s,geometry.k,local_frame);
        auto shadow=controller;
        auto clean=[&]{
            view.hand_task.discard();
            view.ik.discard();
            view.ik.solver.reset();
            clipped=0;
        };
        try{
            check(shadow.start(state),"preheat_start");
            const auto ignored=shadow.step(state);
            check(gate.validate_command(ignored,caps) && view.ik.pending &&
                  !view.ik.enabled && view.hand_task.candidate().fraction==0,"preheat_scope");
            // The first real sample must anchor before enabling arm IK. Warm
            // its QP separately on a local output, without faking a commit.
            mt::Outputs dry{};
            dry.action=view.ik.baseline;
            dry.raw_action=mt::ActionMap(ActionScale,ActionOffset).raw_from_applied(dry.action);
            for(int side=0;side<2;++side){
                auto target=view.ik.solver.goal(side);
                target.enabled=true;
                view.ik.solver.set_goal(side,target);
            }
            view.ik.solver.apply(dry,state,TrialArmIk::dt);
            check(finite(dry.action) && finite(dry.raw_action),"preheat_nonfinite");
        }catch(...){clean();throw;}
        clean();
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
        primary=s.seq;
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
        return result;
    }
    void discard_unissued(Ns seq){
        check(before && seq==primary,"drop_identity");
        controller=std::move(*before);
#ifdef RSI3_INIT
        view.hand_task.discard();
        view.ik.discard();
#endif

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
#ifdef RSI3_INIT
        view.hand_task.commit();
        view.ik.commit();
#endif

        before.reset();++commits;
    }
#endif
};

// Only this worker executes the native model. Submissions are acknowledged by
// the owner after a successful return, while the worker is parked.
struct Inference {
    TeleopPolicy policy;
    std::mutex mu;
    std::condition_variable changed;
    enum State {idle,requested,done,failed} state=idle;
    Sample input{};
    Position output{};
    Ns finished=0,first_worker_begin=0,first_worker_end=0;
    std::exception_ptr failure;
    bool stopping=false,warming=false;
    std::thread thread;
    Inference():thread([this]{
        CpuScope cpu({5,6,7});
        std::unique_lock lock(mu);
        for(;;){
            changed.wait(lock,[&]{return stopping||state==requested;});
            if(stopping)return;
            lock.unlock();
            try{
                if(warming){
                    policy.preheat(input);
                    finished=now();
                }else{
                    const bool first=!first_worker_begin;
                    if(first)first_worker_begin=now();
                    output=policy.propose(input);finished=now();
                    if(first)first_worker_end=finished;
                }
                lock.lock();
                state=done;
            }catch(...){
                if(!lock.owns_lock())lock.lock();
                failure=std::current_exception();state=failed;
            }
        }
    }){}
    void stop(){
        if(!thread.joinable())return;
        {std::lock_guard l(mu);stopping=true;}
        changed.notify_one();thread.join();
    }
    ~Inference(){stop();}
    void warm_request(const Sample& s){
        {std::lock_guard l(mu);
         check(state==idle && !stopping && !warming && !first_worker_begin && !policy.before,
               "preheat_overlap");
         input=s;warming=true;state=requested;}
        changed.notify_one();
    }
    bool warm_finished(Ns& when){
        std::lock_guard l(mu);
        if(state==failed)std::rethrow_exception(failure);
        check(warming,"preheat_not_pending");
        if(state!=done)return false;
        when=finished;warming=false;state=idle;
        return true;
    }
    void request(const Sample& s){
        {std::lock_guard l(mu);check(state==idle && !warming && !stopping && !policy.before,"native_overlap");
         input=s;state=requested;}
        changed.notify_one();
    }
    bool receive(Position& p,Ns& when){
        std::lock_guard l(mu);
        if(state==failed)std::rethrow_exception(failure);
        check(!warming,"preheat_cannot_dispatch");
        if(state!=done)return false;
        p=output;when=finished;state=idle;return true;
    }
};
} // namespace station
