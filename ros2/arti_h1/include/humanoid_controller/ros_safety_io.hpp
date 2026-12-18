#ifndef HUMANOID_CONTROLLER_ROS_SAFETY_IO_HPP_
#define HUMANOID_CONTROLLER_ROS_SAFETY_IO_HPP_

// safety::SafetyIO over the safety_link node (ros2/arti_h1/src/safety_link_node.cpp), for a controller node.
//   feed() + set_host_state()  -> one SafetyHostState per controller tick (tick + 1 per feed). The safety_link node
//                                 feeds the ESP32 heartbeat counter once per new tick, so a hung controller loop stops
//                                 the counter even though the safety_link node keeps running.
//   view()                     <- the last SafetyStatus; its status age grows while no message arrives, so a stalled
//                                 safety_link node (or stalled messaging) reads as "link lost" (healthy() false), which
//                                 the robot class treats as an emergency stop once motor power was confirmed.
//   request_rearm / request_tof_cal -> sequence numbers in the next SafetyHostState.

#include <chrono>
#include <cstdint>
#include <mutex>
#include <optional>

#include <rclcpp/rclcpp.hpp>

#include "humanoid_controller/msg/safety_host_state.hpp"
#include "humanoid_interfaces/msg/safety_status.hpp"
#include "safety/safety_link.hpp"

namespace humanoid_controller {

namespace topics {
constexpr const char* kSafetyStatus = "safety_link/status";           // SafetyStatus, safety_link -> controller
constexpr const char* kSafetyHostState = "safety_link/host_state";    // SafetyHostState, controller -> safety_link
} // namespace topics

class RosSafetyIO : public safety::SafetyIO {
public:
    RosSafetyIO(rclcpp::Node& node, const safety::safety_link_config_t& config);

    void start() override;

    // Power request off (a few messages; the safety_link node also drops it when the host state stops arriving).
    void stop() override;

    void feed() override;

    void set_host_state(uint8_t mode, bool power_req, bool soft_estop, bool stood) override;

    void request_tof_cal() override;

    bool request_rearm(bool host_estop_latched, const char** why) override;

    safety::LinkView view() const override;

    const safety::safety_link_config_t& config() const override { return config_; }

private:
    void publish();

    rclcpp::Node& node_;

    const safety::safety_link_config_t config_;

    rclcpp::Publisher<msg::SafetyHostState>::SharedPtr pub_;

    rclcpp::Subscription<humanoid_interfaces::msg::SafetyStatus>::SharedPtr sub_;

    mutable std::mutex mutex_;

    std::optional<humanoid_interfaces::msg::SafetyStatus> status_;

    std::chrono::steady_clock::time_point status_time_{};

    bool started_{false};

    msg::SafetyHostState host_{};
};

} // namespace humanoid_controller

#endif // HUMANOID_CONTROLLER_ROS_SAFETY_IO_HPP_
