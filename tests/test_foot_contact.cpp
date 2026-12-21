// Host-only test of estimation/foot_contact.hpp.

#include <stdexcept>

#include "estimation/foot_contact.hpp"
#include "tests/check.hpp"

namespace {

using estimation::FootContact;
using estimation::FootContactLimits;
using estimation::FootContactOutput;
using estimation::FootState;

const double kG = FootContact::kGravity;
const double kDt = 0.005;   // 200 Hz

FootContactLimits limits() {
    FootContactLimits l{};
    l.still_gyro = 0.15;
    l.still_accel = 0.8;
    l.still_time = 0.04;
    l.moving_gyro = 0.6;
    l.moving_accel = 3.0;
    l.release_time = 0.02;
    l.impact_accel = 15.0;
    l.slip_gyro = 0.3;
    l.max_gap = 0.05;
    return l;
}

struct Feeder {
    FootContact contact{limits()};
    double t{0.0};
    FootContactOutput last{};
    int impacts{0};
    int slips{0};
    int touchdowns{0};
    double touchdown_time{-1.0};

    void run(double seconds, double gyro, double accel_norm) {
        const int n = static_cast<int>(seconds / kDt + 0.5);
        for (int i = 0; i < n; ++i) {
            const double g[3] = {gyro, 0.0, 0.0};
            const double a[3] = {0.0, 0.0, accel_norm};
            last = contact.update(t, g, a);
            if (last.impact) ++impacts;
            if (last.slip) ++slips;
            if (last.touchdown) {
                ++touchdowns;
                touchdown_time = last.touchdown_time;
            }
            t += kDt;
        }
    }
};

void test_limits_are_checked() {
    FootContactLimits l = limits();
    l.moving_gyro = l.still_gyro;
    bool threw = false;
    try {
        FootContact c(l);
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    CHECK(threw);

    l = limits();
    l.slip_gyro = 1.0;   // above moving_gyro
    threw = false;
    try {
        FootContact c(l);
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    CHECK(threw);
}

void test_starts_unknown_then_contact() {
    Feeder f;
    f.run(kDt, 0.0, kG);
    CHECK(f.last.state == FootState::kUnknown);
    f.run(0.03, 0.0, kG);
    CHECK(f.last.state == FootState::kUnknown);   // not still for long enough yet
    f.run(0.03, 0.0, kG);
    CHECK(f.last.state == FootState::kContact);
    CHECK_EQ(f.touchdowns, 1);
}

void test_swing_impact_contact() {
    Feeder f;
    f.run(0.1, 0.0, kG);
    CHECK(f.last.state == FootState::kContact);

    f.run(0.2, 2.0, kG + 5.0);                    // swing
    CHECK(f.last.state == FootState::kSwing);
    CHECK_EQ(f.slips, 0);

    const double impact_at = f.t;
    f.run(0.01, 1.0, kG + 30.0);                  // touchdown spike
    CHECK_EQ(f.impacts, 1);
    CHECK(f.last.state == FootState::kSwing);

    f.run(0.1, 0.0, kG);                          // settles
    CHECK(f.last.state == FootState::kContact);
    CHECK_EQ(f.touchdowns, 2);
    CHECK(f.touchdown_time > impact_at - 1e-9 && f.touchdown_time < impact_at + 1e-9);
}

void test_short_disturbance_does_not_release() {
    Feeder f;
    f.run(0.1, 0.0, kG);
    f.run(0.01, 1.0, kG);                         // shorter than release_time
    CHECK(f.last.state == FootState::kContact);
    f.run(0.05, 0.0, kG);
    CHECK(f.last.state == FootState::kContact);
    CHECK_EQ(f.touchdowns, 1);
}

void test_slip() {
    Feeder f;
    f.run(0.1, 0.0, kG);
    f.run(0.05, 0.4, kG);                         // turning on the ground: above slip_gyro, below moving_gyro
    CHECK(f.last.state == FootState::kContact);
    CHECK(f.slips > 0);
}

void test_between_thresholds_keeps_swing() {
    Feeder f;
    f.run(0.1, 2.0, kG);
    CHECK(f.last.state == FootState::kSwing);
    f.run(0.2, 0.3, kG);                          // neither still nor moving
    CHECK(f.last.state == FootState::kSwing);
}

void test_gap_makes_unknown() {
    Feeder f;
    f.run(0.1, 0.0, kG);
    CHECK(f.last.state == FootState::kContact);
    f.t += 0.5;                                   // samples lost
    f.run(kDt, 0.0, kG);
    CHECK(f.last.state == FootState::kUnknown);
    f.run(0.06, 0.0, kG);
    CHECK(f.last.state == FootState::kContact);
}

void test_impact_counts_once_per_spike() {
    Feeder f;
    f.run(0.05, 2.0, kG);
    f.run(0.03, 2.0, kG + 40.0);
    f.run(0.03, 2.0, kG);
    f.run(0.03, 2.0, kG + 40.0);
    CHECK_EQ(f.impacts, 2);
}

} // namespace

int main() {
    test_limits_are_checked();
    test_starts_unknown_then_contact();
    test_swing_impact_contact();
    test_short_disturbance_does_not_release();
    test_slip();
    test_between_thresholds_keeps_swing();
    test_gap_makes_unknown();
    test_impact_counts_once_per_spike();
    return test::result("test_foot_contact");
}
