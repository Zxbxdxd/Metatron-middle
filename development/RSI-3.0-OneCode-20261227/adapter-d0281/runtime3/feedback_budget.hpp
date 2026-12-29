#pragma once
// Dispatch uses the original input's mapped time and the measured time of
// the outgoing sample. Never make a proposal younger by attaching a new input.
namespace station {
using namespace field;
struct FeedbackBudget {
    // The general VIO parser can buffer 120 ms for camera diagnostics.
    // S0 position control must also meet the native odometry limit.
    static constexpr Ns motion_pose_limit=field::motion_pose_limit;
    static Ns policy_until(const Sample& s) {
        return std::min({s.mapped+period,s.hand[0]+hand_limit,s.hand[1]+hand_limit,s.pose+motion_pose_limit});
    }
    static Ns current_until(const Sample& s) {
        return std::min({s.mapped+hardware_age,s.hand[0]+hand_limit,s.hand[1]+hand_limit,s.pose+motion_pose_limit});
    }
    static Ns until(const Sample& basis,const Sample& s,Ns stop) {
        return std::min({policy_until(basis),current_until(s),stop});
    }
    static bool can_submit(const Sample& basis,const Sample& s,Ns t,Ns stop) {
        return s.good(t,reserve) && t>=basis.ready && until(basis,s,stop)-t>reserve;
    }
    // A stationary Hold keeps the last confirmed joint target; VIO may be
    // briefly delayed by a camera exposure/transfer while body and hands stay
    // fresh. Motion writes still use motion_pose_limit (100 ms).
    static Ns hold_until(const Sample& s,Ns stop) {
        return std::min({s.mapped+period,s.hand[0]+hand_limit,s.hand[1]+hand_limit,s.pose+pose_limit,stop});
    }
    static bool can_submit_hold(const Sample& basis,const Sample& s,Ns t,Ns stop) {
        return s.good(t,reserve) && t>=basis.ready && hold_until(s,stop)-t>reserve;
    }
    // The next policy can use almost its full 20ms. Prefer an input whose
    // original hands and pose can cover that time. Never redate the data.
    static bool can_start(const Sample& s,Ns t) {
        return s.good(t,reserve) &&
               std::min(s.hand[0],s.hand[1])+hand_limit>=s.mapped+period &&
               s.pose+motion_pose_limit>=s.mapped+period;
    }
    static bool only_late_hand(const Sample& s,Ns t) {
        const Ns mask=s.invalid(t);
        return (mask==8 || mask==16 || mask==24) && s.hand[0]>0 && s.hand[1]>0;
    }
};
} // namespace station
