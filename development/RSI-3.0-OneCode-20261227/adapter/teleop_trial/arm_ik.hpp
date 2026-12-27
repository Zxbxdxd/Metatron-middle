#pragma once
// Included in namespace station. Uses the pinned NVIDIA ArmIkCorrection solver.
// Task and IK use the same measured state and the same un-emphasized hand goal.
struct TrialArmIk {
    using Solver=mt::teleop_trial::ArmIkCorrection;
    static constexpr float dt=.020F;
    const mt::ArmIkSettings settings{};
    Solver solver{FIELD_MODEL,std::vector<std::string>(std::begin(axis_name),std::end(axis_name)),
                  ActionScale,ActionOffset,settings};
    Solver::Offsets accepted_offsets{};
    std::array<float,29> accepted_delta{},baseline{};
    std::array<float,2> peak_error{},peak_norm{};
    Ns committed=0,enabled_count=0,changed_count=0;
    float peak_joint=0,peak_rate_step=0,peak_effective=0,peak_ms=0;
    bool pending=false,enabled=false;
    float step=0,maximum=0,effective=0;

    void refine(mt::Outputs& out,const pd::RobotState& state,const rsi3::StationaryHands& task,
                const Row& low,const Row& high,int& clipped){
        check(!pending,"ik_pending");
        const auto& frame=task.candidate(); // native build already verified stationary + valid support
        enabled=task.accepted().support.valid && frame.support.valid;
        for(int i=0;i<2;++i){
            mt::HandGoal goal{};
            goal.enabled=enabled;
            goal.translation=true;
            goal.rotation=false;
            goal.position=mt::hand_goal_from_offset(frame.support,frame.goal[i],mt::TeleopHandMapping{});
            solver.set_goal(i,goal);
        }
        baseline=out.action;
        const auto raw=out.raw_action;
        solver.apply(out,state,dt);
        const auto& diagnostics=solver.diagnostics();
        const auto& delta=solver.delta();
        check(finite(delta) && finite(out.action) && finite(out.raw_action) &&
              finite(diagnostics.offset_norm_rad) && finite(diagnostics.hand_error_m) &&
              std::isfinite(diagnostics.solve_milliseconds),"ik_nonfinite");
        step=maximum=effective=0;
        for(int j=0;j<29;++j){
            if(j<15 || !enabled)
                check(!delta[j] && baseline[j]==out.action[j] && raw[j]==out.raw_action[j],
                      "ik_outside_active_arm");
            const float budget=std::min(settings.max_offset,settings.max_raw_offset*ActionScale[j]);
            check(std::abs(delta[j])<=budget+1.e-6F,"ik_offset_budget");
            step=std::max(step,std::abs(delta[j]-accepted_delta[j]));
            maximum=std::max(maximum,std::abs(delta[j]));
            // Preserve the original hard limits and inverse map after the native refinement.
            const float q=std::clamp(out.action[j],float(low[j]),float(high[j]));
            const float unrefined=std::clamp(baseline[j],float(low[j]),float(high[j]));
            effective=std::max(effective,std::abs(q-unrefined));
            if(q!=out.action[j]){
                out.action[j]=q;
                out.raw_action[j]=(q-ActionOffset[j])/ActionScale[j];
                ++clipped;
            }
        }
        check(step<=settings.max_rate*dt+1.e-6F,"ik_rate_budget");
        pending=true;
    }
    void discard() noexcept {
        solver.restore(accepted_offsets);
        pending=false;
    }
    void commit(){
        check(pending,"ik_no_proposal");
        accepted_offsets=solver.snapshot();
        accepted_delta=solver.delta();
        const auto& diag=solver.diagnostics();
        ++committed;
        if(enabled)++enabled_count;
        if(effective>1.e-7F)++changed_count;
        peak_joint=std::max(peak_joint,maximum);
        peak_rate_step=std::max(peak_rate_step,step);
        peak_effective=std::max(peak_effective,effective);
        peak_ms=std::max(peak_ms,diag.solve_milliseconds);
        for(int i=0;i<2;++i){
            peak_norm[i]=std::max(peak_norm[i],diag.offset_norm_rad[i]);
            peak_error[i]=std::max(peak_error[i],diag.hand_error_m[i]);
        }
        pending=false;
    }
    nlohmann::json receipt()const {
        return {{"solver","ArmIkCorrection"},{"translation",true},{"rotation",false},
                {"committed",committed},{"enabled_commits",enabled_count},
                {"changed_commits",changed_count},{"peak_offset_rad",peak_joint},
                {"peak_increment_rad",peak_rate_step},{"peak_applied_delta_rad",peak_effective},
                {"peak_arm_norm_rad",peak_norm},{"peak_error_m",peak_error},{"max_solve_ms",peak_ms},
                {"dt_s",dt},{"max_rate",settings.max_rate},{"max_offset",settings.max_offset},
                {"max_raw_offset",settings.max_raw_offset},{"fraction",settings.fraction},
                {"damping",settings.damping},{"soft_limit_factor",settings.soft_limit_factor},
                {"translation_clamp",settings.translation_clamp}};
    }
};
