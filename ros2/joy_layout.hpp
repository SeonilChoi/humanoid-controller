#ifndef HUMANOID_CONTROLLER_JOY_LAYOUT_HPP_
#define HUMANOID_CONTROLLER_JOY_LAYOUT_HPP_

// joy_interface::joy_data_t <-> sensor_msgs/Joy. Fixed index layout (PlayStation names, as joy_data_t):
//   axes    0 stick_lx, 1 stick_ly, 2 stick_rx, 3 stick_ry, 4 l2_analog, 5 r2_analog, 6 dpad_x, 7 dpad_y
//   buttons 0 square, 1 circle, 2 triangle, 3 cross, 4 l1, 5 r1, 6 l2, 7 r2, 8 select, 9 start, 10 center
// F710 (XInput): A = cross, B = circle, X = square, Y = triangle, LB / RB = l1 / r1, BACK = select, START = start.

#include <cstddef>

#include <sensor_msgs/msg/joy.hpp>

#include "hardware/joy/joy_interface.hpp"

namespace humanoid_controller {
namespace joy_layout {

constexpr std::size_t kAxes = 8;
constexpr std::size_t kButtons = 11;

inline void to_msg(const joy_interface::joy_data_t& d, sensor_msgs::msg::Joy& m) {
    m.axes = {d.stick_lx, d.stick_ly, d.stick_rx, d.stick_ry, d.l2_analog, d.r2_analog, d.dpad_x, d.dpad_y};
    m.buttons = {d.square, d.circle, d.triangle, d.cross, d.l1, d.r1, d.l2, d.r2, d.select, d.start, d.center};
}

// A message with the wrong layout reads as released (all zero).
inline joy_interface::joy_data_t from_msg(const sensor_msgs::msg::Joy& m) {
    joy_interface::joy_data_t d{};
    if (m.axes.size() < kAxes || m.buttons.size() < kButtons) return d;
    d.stick_lx = m.axes[0];
    d.stick_ly = m.axes[1];
    d.stick_rx = m.axes[2];
    d.stick_ry = m.axes[3];
    d.l2_analog = m.axes[4];
    d.r2_analog = m.axes[5];
    d.dpad_x = m.axes[6];
    d.dpad_y = m.axes[7];
    d.square = m.buttons[0] != 0;
    d.circle = m.buttons[1] != 0;
    d.triangle = m.buttons[2] != 0;
    d.cross = m.buttons[3] != 0;
    d.l1 = m.buttons[4] != 0;
    d.r1 = m.buttons[5] != 0;
    d.l2 = m.buttons[6] != 0;
    d.r2 = m.buttons[7] != 0;
    d.select = m.buttons[8] != 0;
    d.start = m.buttons[9] != 0;
    d.center = m.buttons[10] != 0;
    return d;
}

} // namespace joy_layout
} // namespace humanoid_controller

#endif // HUMANOID_CONTROLLER_JOY_LAYOUT_HPP_
