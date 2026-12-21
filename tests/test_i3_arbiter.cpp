// I3 command rules of the controller node (ros2/i3_arbiter.hpp). No ROS; time simulated.

#include "ros2/i3_arbiter.hpp"

#include "tests/check.hpp"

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

void test_old_messages_dropped() {
    I3Arbiter a(1, 0.3, 0.5);
    a.set_robot_state(true, false);
    a.on_heartbeat(0.0, 1, 0.8);                    // delayed heartbeat: not a sign of life
    CHECK(!a.on_command(0.0, walk(1, 0.2, 5.0)));
    a.on_heartbeat(0.0, 1, 0.01);
    I3Command late = walk(2, 0.2, 5.0);
    late.age = 0.6;                                 // sent 0.6 s ago
    CHECK(!a.on_command(0.0, late));
    CHECK_EQ(a.tick(0.0).policy, I3Target::kStand);
    I3Command future = walk(3, 0.2, 5.0);
    future.age = -0.6;                              // clocks apart
    CHECK(!a.on_command(0.0, future));
    CHECK_EQ(a.stale(), 3u);

    // a fresh command runs for valid_for counted from its send time
    I3Command c = walk(4, 0.2, 1.0);
    c.age = 0.4;
    CHECK(a.on_command(0.0, c));
    a.on_heartbeat(0.5, 1, 0.01);
    CHECK_EQ(a.tick(0.5).policy, I3Target::kWalk);
    a.on_heartbeat(0.6, 1, 0.01);
    CHECK_EQ(a.tick(0.61).policy, I3Target::kStand);

    // a command whose valid_for is already used up by its age
    I3Command spent = walk(5, 0.2, 0.3);
    spent.age = 0.4;
    CHECK(!a.on_command(0.7, spent));
}

} // namespace

int main() {
    test_joystick_mode_ignores();
    test_needs_heartbeat();
    test_walk_expires_to_stand();
    test_watchdog();
    test_stop_and_mode_change_drop_target();
    test_rejects_other_requests();
    test_old_messages_dropped();
    return test::result("test_i3_arbiter");
}
