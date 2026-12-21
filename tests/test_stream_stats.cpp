// Host-only test of tools/stream_stats.hpp.

#include <cmath>
#include <vector>

#include "tests/check.hpp"
#include "tools/stream_stats.hpp"

namespace {

bool near(double a, double b, double eps = 1e-9) { return std::abs(a - b) < eps; }

void test_empty() {
    const timing::StreamReport r = timing::stream_report({}, {});
    CHECK_EQ(r.count, 0u);
    CHECK(near(r.rate, 0.0));
    const timing::StreamReport one = timing::stream_report({1.0}, {1.0});
    CHECK_EQ(one.count, 1u);
    CHECK(near(one.rate, 0.0));
}

void test_regular() {
    std::vector<double> host, device;
    for (int i = 0; i <= 200; ++i) {
        host.push_back(10.0 + 0.005 * i);
        device.push_back(3.0 + 0.005 * i);
    }
    const timing::StreamReport r = timing::stream_report(host, device);
    CHECK_EQ(r.count, 201u);
    CHECK(near(r.rate, 200.0, 1e-6));
    CHECK(near(r.device_interval.p50, 0.005, 1e-9));
    CHECK(near(r.host_gap_max, 0.005, 1e-9));
    CHECK_EQ(r.lost, 0u);
    CHECK_EQ(r.backwards, 0u);
    CHECK(near(r.clock_ratio, 1.0, 1e-9));
}

void test_lost_and_gap() {
    std::vector<double> host, device;
    for (int i = 0; i <= 100; ++i) {
        if (i >= 40 && i < 43) continue;             // three samples lost
        host.push_back(0.01 * i);
        device.push_back(0.01 * i);
    }
    const timing::StreamReport r = timing::stream_report(host, device);
    CHECK_EQ(r.lost, 3u);
    CHECK(near(r.host_gap_max, 0.04, 1e-9));
}

void test_slow_clock_and_backwards() {
    std::vector<double> host, device;
    for (int i = 0; i <= 100; ++i) {
        host.push_back(0.01 * i);
        device.push_back(0.005 * i);                 // device clock at half speed
    }
    CHECK(near(timing::stream_report(host, device).clock_ratio, 0.5, 1e-9));

    device[50] = device[49];                         // stood still
    device[51] = device[49] - 0.1;                   // went back
    const timing::StreamReport r = timing::stream_report(host, device);
    CHECK_EQ(r.backwards, 2u);
    CHECK(near(r.clock_ratio, 0.0));                 // not reported when the time is not monotonic
}

void test_no_device_time() {
    const timing::StreamReport r = timing::stream_report({0.0, 0.1, 0.2}, {});
    CHECK(near(r.rate, 10.0, 1e-9));
    CHECK_EQ(r.device_interval.count, 0u);
    CHECK(near(r.clock_ratio, 0.0));
}

} // namespace

int main() {
    test_empty();
    test_regular();
    test_lost_and_gap();
    test_slow_clock_and_backwards();
    test_no_device_time();
    return test::result("test_stream_stats");
}
