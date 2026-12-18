#ifndef HUMANOID_CONTROLLER_TOPICS_HPP_
#define HUMANOID_CONTROLLER_TOPICS_HPP_

// Topic and service names between the hardware nodes and a controller node. Relative names: they resolve in the
// node's namespace (the launch files use the root namespace, so "motor_bus/commands" is "/motor_bus/commands").

#include <cstdint>
#include <string>

#include <rclcpp/qos.hpp>

namespace humanoid_controller {
namespace topics {

// motor_bus node
constexpr const char* kMotorCommands = "motor_bus/commands";               // MotorCommands, controller -> bus
constexpr const char* kMotorStates = "motor_bus/states";                   // MotorStates, bus -> controller
constexpr const char* kMotorGetInfo = "motor_bus/get_info";                // GetMotorInfo
constexpr const char* kMotorSetHomingOffset = "motor_bus/set_homing_offset";   // SetHomingOffset
constexpr const char* kMotorStop = "motor_bus/stop";                       // std_srvs/Trigger: MotorManager::stop

// imu node: one pair of topics per IMU, by its sensor.yaml index
inline std::string imu_data(uint8_t index) { return "imu/imu_" + std::to_string(index) + "/data"; }   // sensor_msgs/Imu
inline std::string imu_temperature(uint8_t index) {                                                     // sensor_msgs/Temperature
    return "imu/imu_" + std::to_string(index) + "/temperature";
}
constexpr const char* kImuNoRotationUpdate = "imu/no_rotation_update";     // NoRotationUpdate

// joy node
constexpr const char* kJoy = "joy/state";                                  // sensor_msgs/Joy (joy_layout.hpp)

// QoS of the high-rate data inside the robot: newest sample only, reliable, volatile (intra-process capable)
inline rclcpp::QoS data_qos() { return rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile(); }

} // namespace topics
} // namespace humanoid_controller

#endif // HUMANOID_CONTROLLER_TOPICS_HPP_
