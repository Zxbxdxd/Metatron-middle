#pragma once
// Simulation-identical actuator target expansion (rsi_sim2real/tracking.py::expand).
// Pure arithmetic only: no policy, sensor, DDS or safety decision lives here.
//
// Simulation (minimal.py Native.samples / tracking.py expand) applies every
// accepted 50 Hz policy target on 8 x 2.5 ms motor slots, holds the previous
// target for 2 slots (5 ms latency), and linearly ramps large changes over up
// to 6 slots:
//   extent = max(max_j(|dq_j| * |kp_j|) / 12.0, max_j(|dq_j|) / 0.22)
//   span   = clamp(ceil(extent), 1, 6)
// The endpoint and PD gains are never modified.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace station {
template <std::size_t N>
struct TargetRamp {
    static constexpr int slots = 8;
    static constexpr int latency = 2;
    using Q = std::array<double, N>;

    static int span(const Q& previous, const Q& target, const Q& kp) {
        double extent = 0.;
        for (std::size_t j = 0; j < N; ++j) {
            const double dq = std::abs(target[j] - previous[j]);
            extent = std::max(extent, dq * std::abs(kp[j]) / 12.);
            extent = std::max(extent, dq / .22);
        }
        const int n = static_cast<int>(std::ceil(extent));
        return std::clamp(n, 1, slots - latency);
    }

    static std::array<Q, slots> expand(const Q& previous, const Q& target, const Q& kp) {
        std::array<Q, slots> out{};
        for (auto& row : out) row = target;
        const int n = span(previous, target, kp);
        for (int i = 0; i < latency; ++i) out[i] = previous;
        for (int k = 1; k < n; ++k) {
            for (std::size_t j = 0; j < N; ++j)
                out[latency + k - 1][j] = previous[j] + (target[j] - previous[j]) * k / n;
        }
        return out;
    }

    // Wall-clock slot selection at 2.5 ms resolution. A deferred Hold slot
    // advances naturally with elapsed time and saturates at the endpoint.
    static int index(std::int64_t elapsed_ns, std::int64_t slot_ns = 2'500'000LL) {
        if (elapsed_ns <= 0) return 0;
        const std::int64_t i = elapsed_ns / slot_ns;
        return i >= slots ? slots - 1 : static_cast<int>(i);
    }
};
} // namespace station
