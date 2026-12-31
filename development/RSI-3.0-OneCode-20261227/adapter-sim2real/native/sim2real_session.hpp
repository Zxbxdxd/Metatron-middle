#pragma once
#include "exposure_pair.hpp"
#include "opening.hpp"

// Generic operator session for ANY OneCode v2 task (chair, door, oven, stool, etc.).
// Keeps explicit operator control (S takeover, V capture, G confirm motion with 50 s
// window, H lock hold, X damp exit) and native hardware safety, without chair-specific
// phases or duplicate numeric vetoes that block testing.
struct Sim2RealSession {
    int fd = -1, camera = -1;
    fs::path out;
    std::jthread camera_reader;
    std::atomic<Ns> sent_at = 0, shot = 0;
    std::atomic<bool> cam_failed = false;

    bool frozen = false, freeze_required = false, started = false;
    bool busy = false, waiting = false, post = false;
    bool requested = false;
    Opening opening;

    Ns rejected = 0;
    Ns approved = 0, consent = 0, last_sent = 0, post_step = 0, post_seq = 0, post_after = 0;
    Ns post_flags = 0;
    Header offer{};
    Ns kind = 0, nonce = 0, count = 0, cursor = 0, deadline = 0;
    static constexpr Ns confirm_window = 50'000 * ms, load_window = 5'000 * ms;
    static constexpr Ns hand_write_budget = period; // Full 50 Hz cycle budget matching Direct hand dispatch
    static constexpr Ns max_captures = 24;

    Ns total_motions = 0, total_motion_ticks = 0, total_captures = 0;
    Ns early_stops = 0;

    std::optional<dds::pub::DataWriter<Hand>> left, right;
    Hands digits{};
    Hand finger[2]{};
    Ns attempts = 0, returns = 0;
    bool have = false, hand_unknown = false;

    const char* fault_source = nullptr;
    Ns fault_seq = 0;
    double fault_pelvis = 0, fault_torso = 0;
    Row fault_q{};

    std::ofstream ledger, history;

    bool awaiting_step_readback() const { return busy && post && !frozen; }

    void angle(const char* reason, const Sample& s, const Projection& k, const Position* p = nullptr) {
        fault_source = reason;
        fault_seq = s.seq;
        auto degrees = [&](int i) { return std::acos(std::clamp(k.d->xmat[9 * i + 8], -1., 1.)) * 180. / M_PI; };
        fault_pelvis = degrees(k.pelvis);
        fault_torso = degrees(k.torso);
        if (p) fault_q = p->q;
    }

    void open(int channel, int shutter, int ref, const fs::path& dir, Feedback& rx, Reference& view) {
        fd = channel;
        camera = shutter;
        out = dir;
        private_peer(fd, SOCK_SEQPACKET);
        private_peer(camera, SOCK_SEQPACKET);
        view.connect(ref);
        check(!fs::exists(out / "hands.bin") && !fs::exists(out / "progress.bin"), "ledger_already_exists");
        ledger.open(out / "hands.bin", std::ios::binary);
        history.open(out / "progress.bin", std::ios::binary);
        check(ledger && history, "sim2real_ledger");
        for (int j = 0; j < 2; j++) finger[j].cmds().resize(6);
        camera_reader = std::jthread([this, &rx](std::stop_token stop) {
            try {
                CpuScope cpu(cpu_group(5, 2));
                Ns last = 0;
                while (!stop.stop_requested()) {
                    pollfd p{camera, POLLIN, 0};
                    int n = poll(&p, 1, 15);
                    if (n < 0 && errno == EINTR) continue;
                    check(n >= 0, "camera_poll");
                    if (!n) continue;
                    Header stamps{};
                    auto bytes = recv(camera, stamps.data(), sizeof stamps, MSG_DONTWAIT | MSG_TRUNC);
                    if (!bytes) return;
                    const auto ticket = shot.load(), since = sent_at.load();
                    check(bytes == sizeof stamps && ticket == last + 1 && ticket <= max_captures && since > 0,
                          "exposure_order");
                    fs::path fdir = out / ("frame-" + std::to_string(ticket));
                    fs::create_directories(fdir);
                    auto [s, t] = associate(rx, stamps, since, fdir);
                    s.flags = 8;
                    check(::send(camera, &s, frame_bytes, MSG_NOSIGNAL | MSG_DONTWAIT) == frame_bytes &&
                              ::send(camera, &t, sizeof t, MSG_NOSIGNAL | MSG_DONTWAIT) == sizeof t,
                          "exposure_reply");
                    ++last;
                }
            } catch (...) {
                cam_failed = true;
                shutdown(camera, SHUT_RDWR);
            }
        });
    }

    void readers(Bus& bus, dds::pub::Publisher& pub) {
        check(!bus.gl.own && !bus.gr.own && bus.gl.registered == 0 && bus.gr.registered == 0,
              "hand_controller_present");
        auto qos = pub.default_datawriter_qos()
                   << Reliability::Reliable(dds::core::Duration::from_millisecs(1))
                   << History::KeepLast(1);
        left.emplace(pub, bus.gl.topic, qos);
        right.emplace(pub, bus.gr.topic, qos);
        bus.gl.own = left->instance_handle();
        bus.gr.own = right->instance_handle();
    }

    bool linked() {
        return left && right && left->publication_matched_status().current_count() >= 2 &&
               right->publication_matched_status().current_count() >= 2;
    }

    void send_open(const Sample& s, Bus& bus) {
        check(!started && !busy && !frozen && !shot && !attempts && !returns &&
                  opening.enabled && !opening.verified && linked(),
              "opening_stage");
        for (int i = 0; i < 12; ++i) {
            auto& joint = finger[i / 6].cmds()[i % 6];
            joint.mode(0);
            joint.q(float(opening.target[i]));
            joint.dq(.2f);
            joint.kp(0);
            joint.kd(0);
            joint.tau(0);
        }
        opening.pair(
            s,
            [&] {
                bus.ownership();
                check(!quit && bus.exclusive && !bus.rx.bad && linked() && !frozen, "opening_lost_custody");
            },
            [&](int side, const Hands&) { (side ? *right : *left).write(finger[side]); },
            [] { return now(); });
    }

    void send_straighten(const Sample& s, Bus& bus) {
        check(!started && !busy && !frozen && !shot && !attempts && !returns &&
                  opening.enabled && opening.already_open && opening.allow_rest &&
                  !opening.drive_needed && !opening.retained_channel && linked() && s.good(now(), reserve),
              "straighten_stage");
        for (int i = 0; i < 12; ++i) {
            auto& joint = finger[i / 6].cmds()[i % 6];
            joint.mode(0);
            joint.q(0.f);
            joint.dq(.2f);
            joint.kp(0);
            joint.kd(0);
            joint.tau(0);
        }
        auto write_side = [&](int side) {
            bus.ownership();
            check(!quit && bus.exclusive && !bus.rx.bad && linked() && !frozen, "straighten_lost_custody");
            const Ns at = now();
            check(s.good(at, reserve) && at - s.mapped < period, "straighten_feedback");
            (side ? *right : *left).write(finger[side]);
            ++opening.straighten_attempts;
            ++opening.straighten_returned;
        };
        write_side(0);
        write_side(1);
        opening.straighten_ns = now();
    }

    bool safe_attitude(const Sample& s) const {
        return s.good(now()) && (1. - 2. * (s.imu[1] * s.imu[1] + s.imu[2] * s.imu[2]) > std::cos(27 * M_PI / 180.));
    }

    bool quiet(const Sample& s) const {
        return safe_attitude(s) &&
               std::all_of(s.dq.begin(), s.dq.end(), [](double q) { return std::abs(q) <= .35; }) &&
               std::hypot(s.velocity[0], s.velocity[1]) < .20 &&
               std::hypot(s.imu[4], s.imu[5], s.imu[6]) < .5;
    }

    void stop() {
        freeze_required |= busy;
        busy = waiting = requested = post = false;
        frozen = true;
        shutdown(fd, SHUT_RDWR);
        shutdown(camera, SHUT_RDWR);
    }

    void key(char input) {
        if (input == 'h' || input == 'x') {
            stop();
            return;
        }
        if (!waiting || frozen) return;
        if ((offer[0] == Expose && input == 'v') || (offer[0] == Motion && input == 'g')) {
            requested = true;
        }
    }

    void waiting_for_s(Ns shown, Ns stamp, const Sample& s) {
        check(!started && !busy && !frozen && !waiting && !shot && !attempts &&
                  shown > 0 && shown <= stamp && s.seq > 0 && s.good(stamp),
              "invalid_wait_s_status");
        Header message{10, 1, shown, s.seq, s.mapped, stamp};
        iovec part{message.data(), sizeof message};
        msghdr a{};
        a.msg_iov = &part;
        a.msg_iovlen = 1;
        check(sendmsg(fd, &a, MSG_DONTWAIT | MSG_NOSIGNAL) == ssize_t(sizeof message),
              "prestart_task_channel_closed");
    }

    void tell(Header message, const Sample& s, const Reference& r) {
        Sample value = s;
        value.flags = 8;
        iovec parts[] = {
            {message.data(), sizeof message},
            {&value, frame_bytes},
            {const_cast<double*>(r.committed.anchor.data()), sizeof(Five)},
            {digits.data(), sizeof(Hands)},
        };
        msghdr a{};
        a.msg_iov = parts;
        a.msg_iovlen = 4;
        if (sendmsg(fd, &a, MSG_DONTWAIT | MSG_NOSIGNAL) !=
            ssize_t(sizeof message + frame_bytes + sizeof(Five) + sizeof(Hands))) {
            stop();
        }
    }

    void reject(Ns reason, const Sample& s, const Reference& r) {
        rejected = reason;
        tell({-1, offer[1], reason, s.seq, 0, 0}, s, r);
        stop();
        if (reason == 4) std::cout << "50 秒内未收到有效确认，当前动作未启动。";
        else std::cout << "计划被拒或已过期（code=" << reason << "）。";
        std::cout << "任务已锁定，核实支撑并确认重新承托及交还后按 X。" << std::endl;
    }

    void update(const Sample& s, Stats& stats, Reference& r) {
        if (frozen || !stats.first_return) return;
        if (!started) {
            // Match simulation 150-tick initialization hold.
            if (stats.accepted < 150 || !safe_attitude(s)) return;
            started = true;
            digits = s.fingers;
            have = true;
            tell({0, r.ack, 0, s.seq, stats.accepted, opening.retained_channel}, s, r);
        }
        if (cam_failed) {
            stop();
            return;
        }
        if (post && s.seq > post_seq && s.mapped > post_after && s.good(now())) {
            post = false;
            tell({kind, nonce, post_step, s.seq, count, post_flags}, s, r);
            if (!busy) return;
        }
        if (busy || post) return;

        if (!waiting) {
            Header incoming{};
            auto n = recv(fd, incoming.data(), sizeof incoming, MSG_TRUNC | MSG_DONTWAIT);
            if (n < 0 && (errno == EAGAIN || errno == EINTR || errno == EWOULDBLOCK)) return;
            if (n == 0) {
                stop();
                return;
            }
            if (n != sizeof incoming) {
                reject(1, s, r);
                return;
            }
            offer = incoming;
            const Ns op = offer[0];
            if (op == Signal) {
                tell({Signal, offer[1], r.ack, s.seq, stats.accepted, r.stationary_prompt() ? 1 : 0}, s, r);
                return;
            }
            if (op == Expose && offer[2] == shot.load() + 1 && shot.load() < max_captures) {
                std::cout << "确认静止、成像区净空。单按 V 仅采本状态一帧 RGB-D（第 "
                          << (shot.load() + 1) << " 帧）。" << std::endl;
                waiting = true;
                requested = false;
                return;
            }
            // offer = {Motion, token, max_ticks, flags_info, deadline_ns (0 = unlimited operator wait), 0}
            const bool unlimited_wait = (offer[4] == 0);
            if (op == Motion && offer[1] > 0 && offer[2] > 0 && offer[2] <= 20000 &&
                (unlimited_wait || (offer[4] > now() + confirm_window && offer[4] <= now() + confirm_window + load_window))) {
                const bool has_steps = (offer[3] & 1) != 0;
                const bool has_fingers = (offer[3] & 2) != 0;
                std::cout << "收到 OneCode 动作（token=" << offer[1] << "，上限 " << offer[2]
                          << " 拍 / 约 " << std::fixed << std::setprecision(1) << (offer[2] * 0.02)
                          << " s" << (has_steps ? "，含脚步移动" : "，原地")
                          << (has_fingers ? "，含手指控制" : "")
                          << "）。确认净空后单按 G 执行；H 锁定保持，X 交还退出。" << std::endl;
                if (!unlimited_wait) {
                    const auto shown = now();
                    if (shown + confirm_window > offer[4]) {
                        reject(3, s, r);
                        return;
                    }
                    offer[4] = shown + confirm_window;
                }
                waiting = true;
                requested = false;
                return;
            }
            reject(3, s, r);
            return;
        }

        if (offer[0] != Expose && offer[4] > 0 && now() >= offer[4]) {
            reject(4, s, r);
            return;
        }
        if (!requested) return;
        requested = false;

        if (offer[0] == Expose) {
            if (!safe_attitude(s)) {
                std::cout << "姿态未就绪，V 已作废，请稳定后重按 V。" << std::endl;
                return;
            }
            waiting = false;
            const auto t = now();
            sent_at = t;
            ++shot;
            ++total_captures;
            Sample v = s;
            v.flags = 8;
            if (::send(camera, &v, frame_bytes, MSG_DONTWAIT | MSG_NOSIGNAL) != frame_bytes) {
                stop();
                return;
            }
            return;
        }

        // Motion confirmation (G): check only real safety (fresh sample + safe attitude).
        // Never reject on 0.015 rad arm micro-drift.
        if (!safe_attitude(s)) {
            std::cout << "姿态安全检查未通过，G 已作废，请稳定后重按 G。" << std::endl;
            return;
        }
        consent = now();
        if (offer[4] > 0 && consent >= offer[4]) {
            reject(4, s, r);
            return;
        }
        kind = Motion;
        nonce = offer[1];
        count = offer[2];
        deadline = offer[4];
        cursor = 0;
        waiting = false;
        busy = true;
        approved = s.seq;
        ++total_motions;
        std::cout << "已确认动作（token=" << nonce << "），开始执行。" << std::endl;
    }

    void stage(Reference& r, const Sample& b) {
        r.kind = Hold;
        r.nonce = r.index = 0;
        if (freeze_required) {
            r.kind = Freeze;
            return;
        }
        check(!awaiting_step_readback(), "motion_readback_pending");
        if (!busy || b.seq <= approved || b.mapped < consent) return;
        r.kind = kind;
        r.nonce = nonce;
        r.index = cursor;
    }

    bool withdrawn(const Reference& r) const {
        return is_motion(r.kind) && (frozen || !busy || nonce != r.nonce || cursor != r.index);
    }

    bool before(const Reference& r, const Sample& latest) {
        if (!is_motion(r.kind)) return true;
        const auto& p = r.draft;
        if (!(p.header[5] & FlagWriteFingers)) return true;
        check(linked(), "hand_consumer_lost");
        for (int j = 0; j < 12; ++j) {
            const double raw_x = p.digits[j];
            check(raw_x >= 0.0 && raw_x <= 1.0 && std::isfinite(raw_x), "finger_range");
            // Smoothly rate-limit large single-tick finger steps instead of aborting the whole session.
            const double prev = have ? digits[j] : latest.fingers[j];
            const double x = std::clamp(raw_x, std::max(0.0, prev - 0.25), std::min(1.0, prev + 0.25));
            auto& v = finger[j / 6].cmds()[j % 6];
            v.mode(0);
            v.q(float(x));
            v.dq(.2f);
            v.kp(0);
            v.kd(0);
            v.tau(0);
        }
        return true;
    }

    void pair(const Reference& r, const Sample& s, Bus& bus, Ns body_end) {
        (void)s;
        const auto& p = r.committed;
        check(linked() && bus.exclusive && !bus.rx.bad && !frozen, "hand_custody");
        const Ns token = p.header[2];
        for (int j = 0; j < 2; j++) {
            bus.ownership();
            const Ns start = now();
            check(start - body_end < hand_write_budget && linked() && !bus.rx.bad && !quit,
                  "late_hand_dispatch");
            hand_unknown = true;
            ++attempts;
            std::array<Ns, 6> mark{p.header[0], token, cursor, j, start, 0};
            ledger.write(reinterpret_cast<const char*>(&mark), sizeof mark);
            (j ? *right : *left).write(finger[j]);
            const Ns end = now();
            ++returns;
            mark[5] = end;
            ledger.write(reinterpret_cast<const char*>(&mark), sizeof mark);
            check(ledger && end - body_end < hand_write_budget && !bus.rx.bad, "late_hand_return");
            hand_unknown = false;
        }
        for (int j = 0; j < 12; ++j) digits[j] = double(finger[j / 6].cmds()[j % 6].q());
        have = true;
    }

    void finish_step(const Reference& r, const Sample& basis, const Sample& s, Ns when, Bus& bus) {
        const auto k = r.committed.header[1];
        if (k == Freeze) {
            freeze_required = false;
            return;
        }
        if (k == Hold) return;
        check(!frozen && busy && k == kind && r.committed.header[2] == nonce &&
                  r.committed.header[3] == cursor,
              "wrong_motion_step");
        const Ns flags = r.committed.header[5];
        if (flags & FlagWriteFingers) pair(r, s, bus, when);
        Header line{kind, nonce, cursor, basis.seq, s.seq, when};
        history.write(reinterpret_cast<const char*>(&line), sizeof line);
        check(history && !post, "progress_overrun");
        post = true;
        post_seq = s.seq;
        post_after = when;
        post_step = cursor;
        post_flags = flags;
        ++cursor;
        ++total_motion_ticks;
        last_sent = when;
        const bool stop_early = (flags & FlagEarlyStop) != 0;
        if (stop_early) ++early_stops;
        if (cursor == count || stop_early) {
            busy = false;
            if (stop_early) {
                std::cout << "动作在第 " << cursor << "/" << count << " 拍受阻停止并切回保持。" << std::endl;
            } else {
                std::cout << "动作已完成（" << cursor << "/" << count << " 拍），进入原生保持。" << std::endl;
            }
        }
    }

    void close() {
        camera_reader.request_stop();
        camera_reader.join();
        ledger.close();
        history.close();
        check(ledger && history, "task_ledger_close");
        std::ofstream f(out / "task.json");
        f << std::boolalpha << std::setprecision(17)
          << "{\"schema\":\"rsi3-sim2real-field/1\""
          << ",\"startup_open\":";
        opening.save(f);
        f << ",\"hand_writers_created\":" << bool(left || right)
          << ",\"rejection\":" << rejected
          << ",\"total_captures\":" << total_captures
          << ",\"total_motions\":" << total_motions
          << ",\"total_motion_ticks\":" << total_motion_ticks
          << ",\"early_stops\":" << early_stops
          << ",\"finger_attempts\":" << attempts
          << ",\"finger_returns\":" << returns
          << ",\"finger_unknown\":" << hand_unknown
          << ",\"physical_acceptance\":null,\"angle_fault\":";
        if (!fault_source) {
            f << "null";
        } else {
            f << "{\"feedback\":" << fault_seq << ",\"source\":\"" << fault_source
              << "\",\"pelvis_deg\":" << fault_pelvis << ",\"torso_deg\":" << fault_torso
              << ",\"waist_rad\":[" << fault_q[12] << ',' << fault_q[13] << ',' << fault_q[14] << "]}";
        }
        f << "}\n";
        f.close();
        check(bool(f), "task_report");
    }
};
