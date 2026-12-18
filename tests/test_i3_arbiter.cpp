// I3 command rules of the controller node (ros2/include/humanoid_controller/i3_arbiter.hpp). No ROS; time simulated.

#include "humanoid_controller/i3_arbiter.hpp"

#include "check.hpp"

using humanoid_controller::I3Arbiter;
using humanoid_controller::I3Command;
using humanoid_controller::I3Target;

namespace {

I3Command walk(uint32_t seq, double vx, double valid_for) {
    I3Command c;
    c.major = 1;
    c.seq = seq;
    c.request = I3Target::kWalk;
    c.vx = vx;
    c.valid_for = valid_for;
    return c;
}

void test_joystick_mode_ignores() {
    I3Arbiter a(1, 0.3);
    a.on_heartbeat(0.0, 1);
    a.set_robot_state(false, false);
    CHECK(!a.on_command(0.0, walk(1, 0.2, 1.0)));
    CHECK_EQ(a.tick(0.0).policy, I3Target::kStand);
}

void test_needs_heartbeat() {
    I3Arbiter a(1, 0.3);
    a.set_robot_state(true, false);
    CHECK(!a.on_command(0.0, walk(1, 0.2, 1.0)));   // never seen a heartbeat
    a.on_heartbeat(0.0, 2);                         // other major
    CHECK(!a.on_command(0.0, walk(1, 0.2, 1.0)));
    a.on_heartbeat(0.0, 1);
    CHECK(a.on_command(0.0, walk(1, 0.2, 1.0)));
    CHECK_EQ(a.tick(0.1).policy, I3Target::kWalk);
}

void test_walk_expires_to_stand() {
    I3Arbiter a(1, 10.0);
    a.on_heartbeat(0.0, 1);
    a.set_robot_state(true, false);
    CHECK(a.on_command(0.0, walk(7, 0.2, 0.5)));
    const auto r0 = a.tick(0.4).revision;
    CHECK_EQ(a.tick(0.4).policy, I3Target::kWalk);
    CHECK_EQ(a.tick(0.6).policy, I3Target::kStand);
    CHECK(a.tick(0.6).revision != r0);
    CHECK_EQ(a.last_command_seq(), 7u);
}

void test_watchdog() {
    I3Arbiter a(1, 0.3);
    a.on_heartbeat(0.0, 1);
    a.set_robot_state(true, false);
    CHECK(a.on_command(0.0, walk(1, 0.2, 5.0)));
    CHECK_EQ(a.tick(0.2).policy, I3Target::kWalk);
    CHECK_EQ(a.tick(0.5).policy, I3Target::kStand);
    CHECK(a.watchdog_tripped());
    CHECK(!a.on_command(0.5, walk(2, 0.2, 5.0)));   // heartbeat still stale
}

void test_stop_and_mode_change_drop_target() {
    I3Arbiter a(1, 10.0);
    a.on_heartbeat(0.0, 1);
    a.set_robot_state(true, false);
    CHECK(a.on_command(0.0, walk(1, 0.2, 5.0)));
    a.set_robot_state(true, true);
    CHECK_EQ(a.tick(0.1).policy, I3Target::kStand);
    CHECK(!a.on_command(0.1, walk(2, 0.2, 5.0)));
    a.set_robot_state(true, false);
    CHECK(a.on_command(0.2, walk(3, 0.2, 5.0)));
    a.set_robot_state(false, false);
    CHECK_EQ(a.tick(0.3).policy, I3Target::kStand);
}

void test_rejects_other_requests() {
    I3Arbiter a(1, 10.0);
    a.on_heartbeat(0.0, 1);
    a.set_robot_state(true, false);
    I3Command c = walk(1, 0.2, 1.0);
    c.request = 3;   // ESTOP: hardware chain only
    CHECK(!a.on_command(0.0, c));
    c.request = I3Target::kWalk;
    c.valid_for = 0.0;
    CHECK(!a.on_command(0.0, c));
    CHECK_EQ(a.ignored(), 2u);
}

} // namespace

int main() {
    test_joystick_mode_ignores();
    test_needs_heartbeat();
    test_walk_expires_to_stand();
    test_watchdog();
    test_stop_and_mode_change_drop_target();
    test_rejects_other_requests();
    return test::result("test_i3_arbiter");
}
