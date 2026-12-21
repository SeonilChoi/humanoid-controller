// Host-only test of tools/timing_stats.hpp (percentiles, missed periods and stalls of a periodic loop).

#include <cmath>
#include <vector>

#include "tests/check.hpp"
#include "tools/timing_stats.hpp"

namespace {

bool near(double a, double b) { return std::abs(a - b) < 1e-9; }

void test_summary() {
    const timing::Summary empty = timing::summarize({});
    CHECK_EQ(empty.count, 0u);
    CHECK(near(empty.max, 0.0));

    std::vector<double> v;
    for (int i = 100; i >= 1; --i) v.push_back(static_cast<double>(i));   // 1..100, unsorted
    const timing::Summary s = timing::summarize(v);
    CHECK_EQ(s.count, 100u);
    CHECK(near(s.mean, 50.5));
    CHECK(near(s.p50, 50.0));
    CHECK(near(s.p99, 99.0));
    CHECK(near(s.max, 100.0));

    const timing::Summary one = timing::summarize({3.0});
    CHECK(near(one.p50, 3.0));
    CHECK(near(one.p99, 3.0));
}

void test_loop_on_time() {
    std::vector<double> ticks;
    for (int k = 0; k < 500; ++k) ticks.push_back(10.0 + 0.02 * k + 0.0001);   // 0.1 ms late every tick
    const timing::LoopReport r = timing::analyze_loop(ticks, 10.0, 0.02, 0.06);
    CHECK_EQ(r.missed, 0u);
    CHECK_EQ(r.stalls, 0u);
    CHECK(near(r.lateness.max, 0.0001));
    CHECK(near(r.interval.max, 0.02));
    CHECK_EQ(r.interval.count, 499u);
}

void test_loop_stall() {
    // tick 3 starts 70 ms late (a 90 ms interval); the loop then catches up without sleeping
    const std::vector<double> ticks = {0.0, 0.02, 0.04, 0.13, 0.131, 0.132, 0.133, 0.14, 0.16};
    const timing::LoopReport r = timing::analyze_loop(ticks, 0.0, 0.02, 0.06);
    CHECK_EQ(r.stalls, 1u);
    CHECK_EQ(r.missed, 3u);   // ticks 3..5 start a period or more after their slot (0.06, 0.08, 0.10)
    CHECK(near(r.interval.max, 0.09));
    CHECK(near(r.lateness.max, 0.07));
}

void test_loop_single_late_tick() {
    // one tick 25 ms late: missed, but the 45 ms interval is under the 60 ms stall limit
    const std::vector<double> ticks = {0.0, 0.02, 0.065, 0.066, 0.08};
    const timing::LoopReport r = timing::analyze_loop(ticks, 0.0, 0.02, 0.06);
    CHECK_EQ(r.missed, 1u);
    CHECK_EQ(r.stalls, 0u);
}

}  // namespace

int main() {
    test_summary();
    test_loop_on_time();
    test_loop_stall();
    test_loop_single_late_tick();
    return test::result("test_timing_stats");
}
