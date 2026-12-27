#pragma once
// One stationary, position-only hand request. No DDS, motor type, camera,
// controller, or task program. Both runtimes can use these same native goals.
#include <protomotions/deployment/metatron_v1_task.hpp>
#include <protomotions/deployment/metatron_v1_sensor.hpp>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <type_traits>

namespace rsi3 {
namespace mt = protomotions::deployment::metatron_v1;
using Task = mt::MetatronTask;
using Point = std::array<float,3>;
using Pair = std::array<Point,2>;

inline void require(bool ok,const char* why) {
    if(!ok) throw std::runtime_error(why);
}
inline std::vector<std::string> body_names(){
    return {"pelvis","head","left_hip_pitch_link","left_hip_roll_link","left_hip_yaw_link",
            "left_knee_link","left_ankle_pitch_link","left_ankle_roll_link",
            "right_hip_pitch_link","right_hip_roll_link","right_hip_yaw_link",
            "right_knee_link","right_ankle_pitch_link","right_ankle_roll_link",
            "waist_yaw_link","waist_roll_link","torso_link","left_shoulder_pitch_link",
            "left_shoulder_roll_link","left_shoulder_yaw_link","left_elbow_link",
            "left_wrist_roll_link","left_wrist_pitch_link","left_wrist_yaw_link","left_rubber_hand",
            "right_shoulder_pitch_link","right_shoulder_roll_link","right_shoulder_yaw_link",
            "right_elbow_link","right_wrist_roll_link","right_wrist_pitch_link","right_wrist_yaw_link",
            "right_rubber_hand"};
}
inline Point xyz(const auto& a,int body){
    return {a[body*3],a[body*3+1],a[body*3+2]};
}
inline float heading(const std::array<float,4>& q){
    return std::atan2(2.F*(q[3]*q[2]+q[0]*q[1]),1.F-2.F*(q[1]*q[1]+q[2]*q[2]));
}
inline float distance(const Point& a,const Point& b){
    return std::hypot(a[0]-b[0],a[1]-b[1],a[2]-b[2]);
}
inline mt::SupportFrame measured_frame(const mt::RecoveryPose& m,float yaw){
    const auto a=xyz(m.positions,13), b=xyz(m.positions,7);
    return {{.5F*(a[0]+b[0]),.5F*(a[1]+b[1]),std::min(a[2],b[2])},yaw,true};
}
inline void require_inside(const Point& p){
    const mt::TeleopHandMapping box{};
    const auto inside=[](float v,auto bounds){return v>=bounds[0] && v<=bounds[1];};
    require(inside(p[0],box.forward_range) && inside(p[1],box.lateral_range) &&
            inside(p[2],box.height_range),"teleop_marker_outside_native_workspace");
}

// The task library is the authority for the two feet, neutral torso,
// emphasis, final prompt clamp, support changes, time slots, and masks.
struct HandsFrame {
    int step=0;
    float fraction=0, heading_goal=0;
    mt::SupportFrame support{};
    Pair start{}, goal{}, observed{}, prompt{}, planted{};
    std::array<float,2> bias{}, error{};
    unsigned replants=0;
    float slip=0, height=0;
};

class StationaryHands {
    // The native task retains support and error feedback. Speculate on the
    // inference thread only. Accepting swaps an index, never copies the plan in
    // the time-critical DDS writer. A discarded first proposal re-anchors.
    struct Bank {
        std::optional<Task> task;
        HandsFrame sample{};
    };
    Bank bank[2]{};
    unsigned active=0;
    bool prepared=false;
    Pair endpoint_{};

    static void check_inputs(const mt::Inputs& in) {
        require(in.booleans(19)[0] && in.floats(4)[0]==0 && in.floats(4)[1]==0,
                "teleop_translation");
        for (int i:{12,13})
            for(auto x:in.booleans(i))require(!x,"teleop_stale_idle_style");
        for(int k=0;k<5;++k) {
            constexpr std::array<int,10> local{1,1,1,0,1,0,1,0,1,0};
            for(int j=0;j<10;++j)
                require(in.booleans(7)[10*k+j]==local[j] && in.booleans(16)[10*k+j]==int(j==1),
                        "teleop_body_masks");
            require(in.booleans(8)[k] && in.booleans(17)[k] &&
                    !in.booleans(2)[k*2] && in.booleans(2)[k*2+1] &&
                    !in.booleans(3)[k*2] && !in.booleans(3)[k*2+1] &&
                    std::abs(in.floats(9)[k]-.1F*(k+1))<1e-6F &&
                    std::abs(in.floats(18)[k]-.1F*(k+1))<1e-6F,"teleop_horizons");
        }
        for(int i:{5,6,10,11})
            for(float x:in.floats(i))require(std::isfinite(x),"teleop_nonfinite_goal");
    }

public:
    static constexpr int duration=151; // S is 1. A advances exactly 150 accepted updates.
    // g0001 entry markers (left/right), metres from the neutral upright torso.
    // The native planted torso is centered above the two ankle references.
    static constexpr Pair torso_marker{{
        {.36382495102872264F, .17822650042095387F, -.057931232365193756F},
        {.3658707269663111F, -.20099313520967776F, -.05122017835446793F}
    }};
    const Pair& endpoint() const {return endpoint_;}
    static_assert(std::is_copy_constructible_v<Task>);
    StationaryHands(mt::FkEngine& fk,const mt::RestPose& rest,const std::string& recovery){
        const float height=rest.upright_height-std::min(rest.positions[7*3+2],rest.positions[13*3+2]);
        require(std::isfinite(height) && height>0,"teleop_upright_height");
        endpoint_=torso_marker;
        for(auto& hand:endpoint_){
            hand[2]+=height;
            require_inside(hand);
        }
        // The native constructor validates this release's recovery resource.
        // Recovery is never an authorized mode of this adapter.
        bank[0].task.emplace(fk,rest,recovery,body_names());
    }
    const HandsFrame& accepted() const {return bank[active].sample;}
    const HandsFrame& candidate() const {
        require(prepared,"missing_teleop_proposal");
        return bank[1-active].sample;
    }

    static float progress(int step){
        require(step>=1 && step<=duration,"teleop_step");
        const float u=float(step-1)/float(duration-1);
        return std::clamp(u*u*u*(10.F+u*(-15.F+6.F*u)),0.F,1.F);
    }
    void build(int step,const mt::RecoveryPose& m,const protomotions::deployment::RobotState& state,
               mt::Inputs& in) {
        require(!prepared && (step==accepted().step+1 || step==accepted().step),
                "teleop_progress_order");
        auto& next=bank[1-active];
        const auto& prior=accepted();
        const auto fraction=progress(step);
        auto& task=next.task.emplace(*bank[active].task);
        auto& f=next.sample;
        f=prior; f.step=step; f.fraction=fraction;
        const auto sensor=mt::reading_from_robot_state(state);
        const auto measured=measured_frame(m,heading(sensor.anchor_rot));
        const Pair feet{xyz(m.positions,13),xyz(m.positions,7)};
        // Match the pinned native task's 0.12 m stance replacement in the
        // same frame, never issue a goal based on the old pair for one cycle.
        bool replant=!prior.step;
        if(prior.step)for(int i=0;i<2;++i)
            replant|=std::hypot(feet[i][0]-prior.planted[i][0],feet[i][1]-prior.planted[i][1])>.12F;
        if(replant){
            f.support=measured;
            f.planted=feet;
            f.heading_goal=measured.yaw;
        }
        std::array<Task::HandTarget,2> target{};
        for(int i=0;i<2;++i){
            const int body=i?32:24;
            const auto point=xyz(m.positions,body);
            f.observed[i]=mt::support_offset(f.support,point);
            if(!prior.step){
                f.start[i]=f.observed[i];
                require_inside(f.start[i]);
            }
            for(int j=0;j<3;++j)
                f.goal[i][j]=std::lerp(f.start[i][j],endpoint_[i][j],fraction);
            target[i].enabled=true;
            target[i].position=mt::hand_goal_from_offset(f.support,f.goal[i],mt::TeleopHandMapping{});
            if(!prior.step)require(distance(target[i].position,point)<2.e-5F,"teleop_first_anchor");
        }
        task.set_teleop(f.heading_goal,{0.F,0.F},target[0],target[1]);
        task.build(in,state);
        require(task.mode()==Task::Mode::kTeleop && task.recovery_phase()==mt::StagedRecovery::Phase::kInactive
                && task.metrics().stationary && task.support().valid,"teleop_mode_not_authorized");
        const auto s=task.support();
        require(distance(s.center,f.support.center)<2.e-5F && std::abs(s.yaw-f.support.yaw)<2.e-5F,
                "teleop_support_mismatch");
        check_inputs(in);
        f.slip=task.metrics().support_slip_m;
        f.replants=task.metrics().replants;
        f.height=task.metrics().torso_height_goal_m;
        f.error=task.metrics().hand_error_m;
        f.bias=task.metrics().prompt_bias_m;
        for(int i=0;i<2;++i){
            const int body=i?32:24;
            f.prompt[i]=mt::support_offset(f.support,xyz(in.floats(5),body));
            require(std::isfinite(f.error[i]) && std::isfinite(f.bias[i]) &&
                    distance(task.measured_hands()[i],xyz(m.positions,body))<2.e-5F,"teleop_feedback");
            if(!prior.step)require(f.error[i]<2.e-5F && f.bias[i]==0,"teleop_initial_bias");
            for(int k=0;k<5;++k){
                require(distance(xyz(in.floats(5),33*k+body),xyz(in.floats(5),body))<2.e-5F &&
                        distance(xyz(in.floats(5),33*k+(i?7:13)),f.planted[i])<2.e-5F,
                        "teleop_reference_changed");
            }
        }
        prepared=true;
    }
    void commit(){
        require(prepared,"teleop_missing_commit");
        active=1-active;
        prepared=false;
    }
    void discard()noexcept {prepared=false;}

};
} // namespace rsi3

