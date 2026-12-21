#ifndef TOOLS_TIMING_STATS_HPP_
#define TOOLS_TIMING_STATS_HPP_

// Timing statistics for the on-board bench tools (policy_bench, loop_jitter, imu_rate). Pure: no clock, no I/O, so
// tests/test_timing_stats.cpp checks it on any PC.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace timing {

struct Summary {
    std::size_t count{0};
    double mean{0.0};
    double p50{0.0};
    double p99{0.0};
    double max{0.0};
};

// Nearest-rank percentile (q in 0..1) of an ascending-sorted vector; 0 for an empty one.
inline double percentile_sorted(const std::vector<double>& sorted, double q) {
    if (sorted.empty()) return 0.0;
    const double rank = std::ceil(q * static_cast<double>(sorted.size()));
    const std::size_t index = rank < 1.0 ? 0 : static_cast<std::size_t>(rank) - 1;
    return sorted[std::min(index, sorted.size() - 1)];
}

inline Summary summarize(std::vector<double> values) {
    Summary s;
    s.count = values.size();
    if (values.empty()) return s;
    std::sort(values.begin(), values.end());
    double sum = 0.0;
    for (const double v : values) sum += v;
    s.mean = sum / static_cast<double>(values.size());
    s.p50 = percentile_sorted(values, 0.50);
    s.p99 = percentile_sorted(values, 0.99);
    s.max = values.back();
    return s;
}

// A periodic loop as its tick start times (seconds, steady clock) against the schedule start + k * period.
struct LoopReport {
    Summary lateness;          // tick start - scheduled start, s (>= 0 up to clock resolution)
    Summary interval;          // time between consecutive tick starts, s
    std::size_t missed{0};     // ticks that started a whole period or more after their scheduled start
    std::size_t stalls{0};     // intervals longer than stall_limit
};

inline LoopReport analyze_loop(const std::vector<double>& tick_starts, double start, double period,
                               double stall_limit) {
    LoopReport r;
    std::vector<double> lateness;
    std::vector<double> interval;
    lateness.reserve(tick_starts.size());
    interval.reserve(tick_starts.size());
    for (std::size_t k = 0; k < tick_starts.size(); ++k) {
        const double late = tick_starts[k] - (start + static_cast<double>(k) * period);
        lateness.push_back(late);
        if (late >= period) ++r.missed;
        if (k > 0) {
            const double dt = tick_starts[k] - tick_starts[k - 1];
            interval.push_back(dt);
            if (dt > stall_limit) ++r.stalls;
        }
    }
    r.lateness = summarize(std::move(lateness));
    r.interval = summarize(std::move(interval));
    return r;
}

}  // namespace timing

#endif  // TOOLS_TIMING_STATS_HPP_
