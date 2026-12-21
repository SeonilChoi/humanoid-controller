#ifndef TOOLS_STREAM_STATS_HPP_
#define TOOLS_STREAM_STATS_HPP_

// Statistics of a sensor that sends samples on its own, each with the sensor's time (device) and the time the
// computer read it (host). Pure: tests/test_stream_stats.cpp checks it on any PC.

#include <cmath>
#include <cstddef>
#include <vector>

#include "tools/timing_stats.hpp"

namespace timing {

struct StreamReport {
    std::size_t count{0};
    double duration{0.0};          // s, host time from the first to the last sample
    double rate{0.0};              // samples per second over 'duration'
    Summary device_interval;       // s between consecutive device times (forward steps only)
    double host_gap_max{0.0};      // s, longest time between two reads that brought samples
    std::size_t lost{0};           // samples missing by the device time: steps of two or more median intervals
    std::size_t backwards{0};      // device time went back or stood still
    double clock_ratio{0.0};       // device time span / host time span (1 = same clock speed); 0 when unknown
};

// host and device: same length, in arrival order. Pass an empty device when the sensor sends no time.
inline StreamReport stream_report(const std::vector<double>& host, const std::vector<double>& device) {
    StreamReport r;
    r.count = host.size();
    if (host.size() < 2) return r;

    r.duration = host.back() - host.front();
    if (r.duration > 0.0) r.rate = static_cast<double>(host.size() - 1) / r.duration;

    for (std::size_t i = 1; i < host.size(); ++i) {
        const double gap = host[i] - host[i - 1];
        if (gap > r.host_gap_max) r.host_gap_max = gap;
    }

    if (device.size() != host.size()) return r;

    std::vector<double> steps;
    steps.reserve(device.size());
    for (std::size_t i = 1; i < device.size(); ++i) {
        const double dt = device[i] - device[i - 1];
        if (dt > 0.0) {
            steps.push_back(dt);
        } else {
            ++r.backwards;
        }
    }

    r.device_interval = summarize(steps);

    const double median = r.device_interval.p50;
    if (median > 0.0) {
        for (const double dt : steps) {
            const double periods = std::round(dt / median);
            if (periods >= 2.0) r.lost += static_cast<std::size_t>(periods) - 1;
        }
    }

    const double device_span = device.back() - device.front();
    if (r.duration > 0.0 && device_span > 0.0 && r.backwards == 0) r.clock_ratio = device_span / r.duration;

    return r;
}

} // namespace timing

#endif // TOOLS_STREAM_STATS_HPP_
