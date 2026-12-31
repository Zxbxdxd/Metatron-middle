#pragma once
#include <axes.hpp>
#include <feedback.hpp>
#include "r2_clock.hpp"
#include <protomotions/deployment/metatron_v1_controller.hpp>
#include <protomotions/deployment/metatron_v1_rest.hpp>
#include <protomotions/deployment/metatron_v1_goals.hpp>
#include <protomotions/deployment/safety.hpp>

// Pure native Metatron S0 37-input actor for sim2real-owner.
// No extra 29-joint target low-pass filter so hardware policy matches simulation.
// Waist target tilt clipping triggers consistently at cap = tilt - 4.0 deg,
// while measured 29.79 deg FK tilt guard and native fall protection stay intact.
namespace station {
using namespace field;
namespace pd = protomotions::deployment;
namespace mt = pd::metatron_v1;
using Clock = std::chrono::steady_clock;
using Cmd = pd::ActuatorCommand;
#include "s0_frames.hpp"
#include "sim2real_reference.hpp"

inline pd::SafetySupervisor safety() {
    pd::SafetyLimits l;
    l.max_abs_command = 5;
    l.max_abs_stiffness = 200;
    l.max_abs_damping = 30;
    l.max_state_age = 250ms;
    l.max_cycle_interval = 250ms;
    l.repeated_state_grace = 120ms;
    return pd::SafetySupervisor(l);
}

inline pd::RobotCapabilities capability() {
    pd::RobotCapabilities c{};
    c.dof_count = 29;
    c.supports_position = true;
    c.has_odometry = c.has_projected_gravity = true;
    return c;
}

inline pd::RobotState state_of(const Sample& s, Projection& geometry, S0Frame& frame, bool check_tilt = true) {
    if (check_tilt) geometry.fk(s, s.q);
    else geometry.kinematics(s, s.q);
    auto* d = geometry.d;
    pd::RobotState r;
    r.sequence = s.seq;
    r.timestamp = Clock::time_point(std::chrono::nanoseconds(s.mapped));
    r.dof_position.assign(s.q.begin(), s.q.end());
    r.dof_velocity.assign(s.dq.begin(), s.dq.end());
    r.dof_torque.assign(s.tau.begin(), s.tau.end());
    r.root_position = s.root;
    r.odometry_velocity = s.velocity;
    r.has_anchor_position = r.has_root_kinematics = r.has_odometry = r.has_projected_gravity = true;
    for (int j = 0; j < 4; j++) {
        r.root_orientation_xyzw[j] = s.imu[(j + 1) % 4];
        r.base_orientation_xyzw[j] = d->xquat[geometry.torso * 4 + (j + 1) % 4];
    }
    const auto* rot = d->xmat + geometry.torso * 9;
    for (int j = 0; j < 3; j++) {
        r.root_angular_velocity[j] = s.imu[4 + j];
        r.projected_gravity[j] = -rot[6 + j];
    }
    (void)frame;
    r.base_position = r.root_position;
    for (int j = 0; j < 3; j++) r.anchor_position[j] = s.root[j] + d->xpos[3 * geometry.torso + j];
    Vec omega{};
    mju_mulMatVec3(omega.data(), d->xmat + 9 * geometry.pelvis, r.root_angular_velocity.data());
    for (int j = 12; j < 15; j++) {
        const int id = geometry.m->actuator_trnid[2 * j];
        for (int k = 0; k < 3; k++) omega[k] += d->xaxis[3 * id + k] * s.dq[j];
    }
    mju_mulMatTVec3(r.base_angular_velocity.data(), rot, omega.data());
    return r;
}

struct Actor {
    Reference view;
    Sample measured{};
    pd::RobotState raw_state_for_guard{};
    Checks geometry;
    pd::SafetySupervisor gate = safety();
    pd::RobotCapabilities caps = capability();
    mt::FkEngine fk{FK_PLAN, true};
    mt::Engine graph{ROBOT_PLAN, true};
    mt::MetatronController controller;
    std::optional<mt::MetatronController> before;
    Cmd pending;
    Ns primary = 0, commits = 0, unissued = 0;
    Ns synced_obs_commits = 0, aligned_obs_commits = 0, aligned_obs_fallbacks = 0;
    Ns max_slot_dt_us = 0, sum_slot_dt_us = 0;
    S0Frame frame;
    int clipped = 0, tilt_clipped = 0;

    Actor()
        : controller(
              mt::ActionMap(ActionScale, ActionOffset),
              [this](mt::Inputs& in, const pd::RobotState& state) { task_goal(in, state); },
              [this](const mt::Inputs& in) { return graph.run(in); }) {
        std::string cap_reason;
        check(gate.validate_capabilities(caps, &cap_reason), "native_binding_caps");
        check(graph.cuda_graph_enabled() && fk.cuda_graph_enabled(), "native_binding_cuda_graph");
        controller.set_refiner([this](mt::Outputs& out, const pd::RobotState&) {
            for (int j = 0; j < 29; j++) {
                const float q = std::clamp(out.action[j], float(geometry.low[j]), float(geometry.high[j]));
                if (q != out.action[j]) {
                    out.action[j] = q;
                    out.raw_action[j] = (q - ActionOffset[j]) / ActionScale[j];
                    ++clipped;
                }
            }
        });
        graph.warmup(15);
    }

    void task_goal(mt::Inputs& in, const pd::RobotState&) {
        // Run native fall detection strictly on the RAW measured hardware state!
        const auto reading = mt::reading_from_robot_state(raw_state_for_guard);
        const auto pose = fk.run(reading);
        check(finite(pose.positions) && finite(pose.rotations), "nonfinite_fk");
        float floor = pose.positions[2];
        for (int j = 1; j < 33; j++) floor = std::min(floor, pose.positions[3 * j + 2]);
        const auto* torso = pose.rotations.data() + 64;
        check(pose.positions[50] - floor >= .5f && 1. - 2. * (torso[0] * torso[0] + torso[1] * torso[1]) >= .25,
              "native_fall_detected");
        view.apply_fetched(in, commits, measured);
    }

    void rehearse(const Sample& s) {
        check(!primary && !before && !commits && !view.ack && !view.pending &&
                  view.kind == Hold && view.fd >= 0,
              "warmup_outside_prestart");
        auto copy = controller;
        auto initial = state_of(s, geometry.k, frame);
        check(copy.start(initial), "preview_start_failed");
        measured = s;
        raw_state_for_guard = initial;
        FeedbackSlotInput zero_fb{};
        zero_fb.slot_start_ns = s.mapped;
        zero_fb.prev_kind = 0;
        view.fetch(s, zero_fb);
        const auto prior = clipped;
        auto output = copy.step(initial);
        check(view.pending && view.draft.header[0] == s.seq && view.draft.header[1] == Hold &&
                  !view.used_cache && output.values.size() == 29 && finite(output.values),
              "preview_reply_failed");
        const int channel = view.fd;
        view = Reference{};
        view.fd = channel;
        measured = Sample{};
        clipped = prior;
    }

    void start(const Sample& s) {
        check(!before && !primary && !commits, "cannot_rearm");
        auto state = state_of(s, geometry.k, frame);
        check(gate.validate_state(state, caps, Clock::now()) && controller.start(state), "native_start");
    }

    Position propose(const Sample& s, const FeedbackSlotInput& fb) {
        check(!before && s.seq > primary, "native_pending_or_replay");
        // Hardware measured FK angle guard always runs strictly on raw `s`.
        raw_state_for_guard = state_of(s, geometry.k, frame, true);
        primary = s.seq;
        measured = s;

        // Fetch 18 task prompt channels AND FeedbackAtSlot (observer_arms) aligned
        // observation in one roundtrip so Tracking.correct and S0 receive the exact
        // same slot-aligned robot view. Stationary Hold reuses cached prompt in C++.
        view.fetch(s, fb);
        Sample policy_sample = s;
        const bool aligned = !view.used_cache && view.draft.obs.valid && !(view.draft.header[5] & FlagGait);
        if (aligned) {
            policy_sample.q = view.draft.obs.q;
            policy_sample.dq = view.draft.obs.dq;
            policy_sample.root = view.draft.obs.root;
            policy_sample.velocity = view.draft.obs.velocity;
            policy_sample.imu = view.draft.obs.imu;
            measured = policy_sample;
        }
        auto policy_state = aligned ? state_of(policy_sample, geometry.k, frame, false) : raw_state_for_guard;
        check(gate.validate_state(policy_state, caps, Clock::now()), "native_state");

        before.emplace(controller);
        pending = controller.step(policy_state);
        check(gate.validate_command(pending, caps) && pending.mode == pd::ControlMode::kPosition &&
                  pending.stiffness.size() == 29 && pending.damping.size() == 29 && pending.armature.empty(),
              "native_command");
        Position result{};
        for (int j = 0; j < 29; j++) {
            result.q[j] = pending.values[j];
            result.kp[j] = pending.stiffness[j];
            result.kd[j] = pending.damping[j];
            check(float(result.kp[j]) == float(Kp[j]) && float(result.kd[j]) == float(Kd[j]) &&
                      result.q[j] >= geometry.low[j] - 1.e-5 && result.q[j] <= geometry.high[j] + 1.e-5,
                  "native_axis_limit_or_gain");
        }
        geometry.effort(result, s);
        // Trigger waist-only target clipping ONLY when the target itself would
        // breach the 29.79 deg native angle guard (leaving all normal simulation
        // targets up to ~27.8 deg 100% untouched), and clip to 23.79 deg (6 deg
        // headroom for fresh IMU evolution before validate()). The measured
        // 29.79 deg FK tilt guard remains completely unchanged.
        double torso_deg = 0, pelvis_deg = 0;
        if (!geometry.k.tilt_ok(s, result.q, &torso_deg, &pelvis_deg)) {
            const double cap = tilt * 180. / M_PI - 6.0;
            Row base = result.q;
            for (int j = 12; j <= 14; ++j) base[j] = s.q[j];
            double t0 = 0, p0 = 0;
            geometry.k.tilt_ok(s, base, &t0, &p0);
            double lo = 0;
            if (std::max(t0, p0) <= cap) {
                double hi = 1;
                for (int it = 0; it < 24; ++it) {
                    const double mid = .5 * (lo + hi);
                    Row probe = result.q;
                    for (int j = 12; j <= 14; ++j) probe[j] = s.q[j] + mid * (result.q[j] - s.q[j]);
                    double t = 0, p = 0;
                    geometry.k.tilt_ok(s, probe, &t, &p);
                    if (std::max(t, p) <= cap) lo = mid;
                    else hi = mid;
                }
            }
            for (int j = 12; j <= 14; ++j) {
                result.q[j] = s.q[j] + lo * (result.q[j] - s.q[j]);
                pending.values[j] = result.q[j];
            }
            ++tilt_clipped;
            geometry.effort(result, s);
        }
        return result;
    }

    void discard_unissued(Ns seq) {
        check(before && seq == primary, "drop_identity");
        controller = std::move(*before);
        view.drop();
        before.reset();
        ++unissued;
    }

#ifndef NO_TX
    void commit(Ns seq, const Low& sent) {
        check(before && seq == primary, "commit_identity");
        // Under TargetRamp (simulation expand()), the body write at policy commit
        // transmits the first latency substep (previous target), while the
        // following 2.5 ms Hold slots advance linearly to the full endpoint.
        // Mode, finite range bounds, PD gains, and zero dq/tau must still match
        // the reviewed pending command exactly; history records the endpoint once.
        for (int j = 0; j < 29; j++) {
            const auto& v = sent.motor_cmd()[j];
            check(v.mode() == 1 && std::isfinite(v.q()) &&
                      v.q() >= float(geometry.low[j]) - 1.e-5f &&
                      v.q() <= float(geometry.high[j]) + 1.e-5f &&
                      v.kp() == float(pending.stiffness[j]) && v.kd() == float(pending.damping[j]) &&
                      v.dq() == 0 && v.tau() == 0,
                  "unexpected_native_wire");
        }
        controller.on_command_accepted(pending);
        if (!view.used_cache && view.draft.obs.valid) {
            if (view.draft.obs.dt_us > 0) {
                ++aligned_obs_commits;
                max_slot_dt_us = std::max(max_slot_dt_us, view.draft.obs.dt_us);
                sum_slot_dt_us += view.draft.obs.dt_us;
            } else {
                ++synced_obs_commits;
            }
        } else if (!view.used_cache) {
            ++aligned_obs_fallbacks;
        }
        view.commit(seq);
        before.reset();
        ++commits;
    }
#endif
};

struct Inference {
    Actor policy;
    std::mutex mu;
    std::condition_variable changed;
    enum State { idle, requested, warming, warmed, done, failed } state = idle;
    Sample input{};
    FeedbackSlotInput fb_input{};
    Position output{};
    Ns finished = 0;
    std::exception_ptr failure;
    bool stopping = false;
    std::thread thread;

    Inference()
        : thread([this] {
              CpuScope cpu(cpu_group(2, 3));
              std::unique_lock lock(mu);
              for (;;) {
                  changed.wait(lock, [&] { return stopping || state == requested || state == warming; });
                  if (stopping) return;
                  const bool preview = state == warming;
                  lock.unlock();
                  try {
                      if (preview) policy.rehearse(input);
                      else output = policy.propose(input, fb_input);
                      finished = now();
                      lock.lock();
                      state = preview ? warmed : done;
                  } catch (...) {
                      if (!lock.owns_lock()) lock.lock();
                      failure = std::current_exception();
                      state = failed;
                  }
                  if (preview) changed.notify_all();
              }
          }) {}

    void stop() {
        if (!thread.joinable()) return;
        {
            std::lock_guard l(mu);
            stopping = true;
        }
        changed.notify_one();
        thread.join();
    }

    ~Inference() { stop(); }

    Ns prime(const Sample& s) {
        std::unique_lock l(mu);
        check(state == idle && !stopping && !policy.before && !policy.primary && !policy.commits,
              "invalid_warmup_request");
        if (!s.good(now(), reserve)) return -1;
        const Ns begin = now();
        input = s;
        state = warming;
        changed.notify_all();
        check(changed.wait_for(l, std::chrono::nanoseconds(warmup_timeout),
                               [&] { return state == warmed || state == failed; }),
              "prestart_worker_timeout");
        if (state == failed) std::rethrow_exception(failure);
        check(!policy.primary && !policy.commits && !policy.view.ack && !policy.view.pending &&
                  !policy.before,
              "prestart_history_changed");
        state = idle;
        return now() - begin;
    }

    void request(const Sample& s, const FeedbackSlotInput& fb) {
        {
            std::lock_guard l(mu);
            check(state == idle && !stopping && !policy.before, "native_overlap");
            input = s;
            fb_input = fb;
            state = requested;
        }
        changed.notify_one();
    }

    bool receive(Position& p, Ns& when) {
        std::lock_guard l(mu);
        if (state == failed) std::rethrow_exception(failure);
        if (state != done) return false;
        p = output;
        when = finished;
        state = idle;
        return true;
    }
};
} // namespace station
