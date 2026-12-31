#pragma once
// Generic 18-channel (10,979 bytes) task prompt + 12-axis Revo2 finger protocol
// for the simulation-identical OneCode -> Metatron conversion layer.
// Only task tensors and finger targets cross this boundary; body actions,
// gains, action history, and hardware safety stay exclusively inside sim2real-owner.
constexpr Ns Hold = 0, Motion = 1, Freeze = 4, Signal = 5, Expose = 6;
constexpr Ns FlagGait = 1, FlagTracking = 2, FlagWriteFingers = 4, FlagEarlyStop = 8, FlagAlignedObs = 16;

inline bool is_motion(Ns k) { return k == Motion; }

using Five = std::array<double, 80>;
using Header = std::array<Ns, 6>;

struct FeedbackSlotInput {
    Ns slot_start_ns = 0;
    Ns prev_kind = 0; // 0 = initial/none, 1 = committed 8-slot ramp, 2 = held endpoint
    std::array<Row, 8> prev_slots_q{};
};
static_assert(sizeof(FeedbackSlotInput) == 1872 && offsetof(FeedbackSlotInput, prev_slots_q) == 16);

struct AlignedObs {
    Ns valid = 0;
    Row q{};
    Row dq{};
    Vec root{};
    Vec velocity{};
    std::array<double, 7> imu{};
    Ns dt_us = 0;
};
static_assert(sizeof(AlignedObs) == 584 && offsetof(AlignedObs, imu) == 520 && offsetof(AlignedObs, dt_us) == 576);

inline void private_peer(int fd, int type) {
    int actual = 0;
    socklen_t n = sizeof actual;
    ucred cred{};
    socklen_t size = sizeof cred;
    check(fd >= 3 && !getsockopt(fd, SOL_SOCKET, SO_TYPE, &actual, &n) && actual == type &&
              !getsockopt(fd, SOL_SOCKET, SO_PEERCRED, &cred, &size) &&
              cred.pid == getppid() && cred.uid == getuid(),
          "foreign_parent_socket");
}

struct ReferencePacket {
    // header = {seq, kind, token, step, status_code, flags}
    Header header{};
    Five anchor{};
    Hands digits{};
    AlignedObs obs{};
    std::array<unsigned char, 10979> bytes{};
};
static_assert(offsetof(ReferencePacket, obs) == 784 && offsetof(ReferencePacket, bytes) == 1368 &&
              frame_bytes == 1184);

struct Reference {
    int fd = -1;
    Ns ack = 0, kind = 0, nonce = 0, index = 0;
    ReferencePacket committed{}, draft{};
    bool pending = false, used_cache = false;
    std::array<float, 29> seed{};

    // Reuse cached Hold prompt locally at 50 Hz when stationary and uncorrected,
    // so Python stays quiet during idle Hold (matching simulation / adapter-d0281)
    // and never adds latency/jitter during vision or AgentHand planning.
    bool stationary_prompt() const {
        return ack && !(committed.header[5] & (FlagGait | FlagTracking | FlagWriteFingers)) &&
               (committed.header[1] == Hold || committed.header[1] == Freeze);
    }

    void connect(int channel) {
        private_peer(channel, SOCK_SEQPACKET);
        fd = channel;
    }

    void fetch(const Sample& s, const FeedbackSlotInput& fb) {
        check(!pending && s.seq > ack, "reference_sequence");
        pending = true;
        used_cache = (kind == Hold) && stationary_prompt();
        if (used_cache) {
            draft = committed;
            draft.header = {s.seq, Hold, 0, 0, 0, 0};
            draft.obs.valid = 0;
            return;
        }
        Header message{s.seq, ack, kind, nonce, index, 2};
        std::array<unsigned char, sizeof(Header) + frame_bytes + sizeof(FeedbackSlotInput)> data{};
        Sample sample = s;
        sample.flags = 8;
        std::memcpy(data.data(), &message, sizeof message);
        std::memcpy(data.data() + sizeof message, &sample, frame_bytes);
        std::memcpy(data.data() + sizeof message + frame_bytes, &fb, sizeof fb);
        check(::send(fd, data.data(), data.size(), MSG_NOSIGNAL | MSG_DONTWAIT) == ssize_t(data.size()),
              "reference_worker_lost");
        pollfd wait{fd, POLLIN, 0};
        check(poll(&wait, 1, 125) == 1, "reference_worker_timeout");
        constexpr size_t size = offsetof(ReferencePacket, bytes) + 10979;
        check(recv(fd, &draft, size, MSG_TRUNC | MSG_DONTWAIT) == ssize_t(size), "reference_packet");
        const auto h = draft.header;
        check(h[0] == s.seq && h[1] == kind && h[2] == nonce && h[3] == index &&
                  (h[5] & ~Ns(FlagGait | FlagTracking | FlagWriteFingers | FlagEarlyStop | FlagAlignedObs)) == 0 &&
                  finite(draft.anchor) && finite(draft.digits),
              "reference_binding");
        if (draft.obs.valid) {
            check((h[5] & FlagAlignedObs) != 0 && !(h[5] & FlagGait) &&
                      finite(draft.obs.q) && finite(draft.obs.dq) && finite(draft.obs.root) &&
                      finite(draft.obs.velocity) && finite(draft.obs.imu),
                  "invalid_aligned_obs");
        }
        if (kind == Motion && index == 0) {
            check(ack > 0, "motion_without_committed_anchor");
            for (int p = 0; p < 5; ++p) {
                const double dx = draft.anchor[16 * p + 3] - committed.anchor[16 * p + 3];
                const double dy = draft.anchor[16 * p + 7] - committed.anchor[16 * p + 7];
                const double dz = draft.anchor[16 * p + 11] - committed.anchor[16 * p + 11];
                check(dx * dx + dy * dy + dz * dz <= 0.35 * 0.35, "motion_origin_discontinuity");
            }
        }
        if (h[5] & FlagWriteFingers) {
            for (double x : draft.digits) check(x >= 0.0 && x <= 1.0, "digits_out_of_range");
        }
    }

    void apply_fetched(mt::Inputs& in, Ns count, const Sample& s) {
        check(pending && draft.header[0] == s.seq, "unfetched_reference_apply");
        size_t used = 0;
        for (int k = 2; k < 20; k++) {
            const auto& spec = mt::kInputs[k];
            const size_t bytes = spec.count() * (spec.is_bool ? 1 : sizeof(float));
            check(used + bytes <= draft.bytes.size(), "prompt_overflow");
            if (spec.is_bool) {
                auto& a = in.booleans(k);
                std::memcpy(a.data(), draft.bytes.data() + used, bytes);
                for (auto v : a) check(v <= 1, "mask_bit");
            } else {
                auto& a = in.floats(k);
                std::memcpy(a.data(), draft.bytes.data() + used, bytes);
                check(finite(a), "prompt_nan");
            }
            used += bytes;
        }
        check(used == draft.bytes.size(), "task_layout");
        const bool gait = (draft.header[5] & FlagGait) != 0;
        for (int i = 0; i < 5; i++) {
            constexpr int ahead[5] = {3, 8, 15, 24, 35};
            const float dt = .02F * ahead[i];
            check(std::abs(in.floats(18)[i] - dt) < 1e-6F && in.booleans(17)[i], "window_clock");
            // R1 Direct Pose (!gait): all 10 global target bits (pos+rot for all 5 bodies) must be 1.
            // FK11 gait (gait): all 5 positions (k=0,2,4,6,8), torso rot (k=1), and both hand rots (k=7,9)
            // must be 1; ankle rotation bits (k=3,5) are 1 for empty/1-hand walk and 0 for 2-hand push (five_point.py).
            for (int k = 0; k < 10; k++) {
                if (!gait || (k != 3 && k != 5)) check(in.booleans(16)[10 * i + k], "missing_global_target");
            }
            if (gait) continue;
            check(in.booleans(19)[0] && in.floats(4)[0] == 0 && in.floats(4)[1] == 0 &&
                      in.booleans(2)[2 * i] && !in.booleans(2)[2 * i + 1] &&
                      in.booleans(3)[2 * i] && in.booleans(3)[2 * i + 1] && in.booleans(13)[i] &&
                      in.booleans(8)[i] && std::abs(in.floats(9)[i] - dt) < 1.e-6F,
                  "R1_prompt_mask");
            for (int k = 0; k < 11; k++) {
                check(bool(in.booleans(12)[11 * i + k]) == (k < 6 || k == 10), "R1_style");
                if (k < 10) check(in.booleans(7)[10 * i + k], "missing_local_target");
            }
        }
        if (!gait) check(in.floats(5) == in.floats(10) && in.floats(6) == in.floats(11), "R1_pose_channels");
        if (!count) {
            for (int j = 0; j < 29; ++j) {
                seed[j] = float((s.q[j] - double(ActionOffset[j])) / double(ActionScale[j]));
                in.floats(30)[j] = seed[j];
            }
        }
        for (int row = 0; row < 8; ++row) {
            if (count <= row + 1) std::copy(seed.begin(), seed.end(), in.floats(28).begin() + 29 * row);
        }
    }

    void commit(Ns seq) {
        check(pending && draft.header[0] == seq, "unpaired_reference_commit");
        if (!used_cache) ack = seq;
        committed = draft;
        pending = false;
    }

    void drop() { pending = false; }
};
