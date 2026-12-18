#ifndef HUMANOID_CONTROLLER_ROS_ROBOT_IO_HPP_
#define HUMANOID_CONTROLLER_ROS_ROBOT_IO_HPP_

// robot_io interfaces (robot/core/robot_io.hpp) over the topics and services of the hardware nodes (motor_bus, imu,
// joy). A controller node creates them on its own node and hands them to its robot class, so the control code is the
// same as in the plain executables.
//
// Threading: the node must be spun by an executor in another thread (the component container). The blocking calls
// (wait_for_info, set_homing_offset, ImuIO::start) are made from the controller's own control thread, never from an
// executor callback.
//
// Stale inputs read the safe way: motor states older than state_timeout = comm_fault (the robot class holds the pose),
// no motor states at all = not running; a joystick message older than joy_timeout = pad lost (released, zero command);
// IMU samples that stop arriving stop changing, which the robot class already treats as "IMU lost".

#include <array>
#include <chrono>
#include <cstdint>
#include <functional>
#include <map>
#include <mutex>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <sensor_msgs/msg/temperature.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "humanoid_controller/msg/motor_commands.hpp"
#include "humanoid_controller/msg/motor_states.hpp"
#include "humanoid_controller/srv/get_motor_info.hpp"
#include "humanoid_controller/srv/no_rotation_update.hpp"
#include "humanoid_controller/srv/set_homing_offset.hpp"
#include "robot/core/robot_io.hpp"

namespace humanoid_controller {

class RosMotorIO : public robot_io::MotorIO {
public:
    RosMotorIO(rclcpp::Node& node, double state_timeout_s, double service_timeout_s);

    // Fetches homing and gains from motor_bus/get_info; retries until it answers or keep_running() is false.
    // Call before the robot class reads gains (its constructor does). Returns false if stopped.
    bool wait_for_info(const std::function<bool()>& keep_running);

    void start() override {}

    // motor_bus/stop: the bus ends as MotorManager::stop does in the plain programs (logged if it does not answer)
    void stop() override;

    void write(const motor_interface::motor_command_t* command) override;

    void read(motor_interface::motor_state_t* status) override;

    bool is_running() const override;

    bool comm_fault() const override;

    const motor_interface::motor_homing_t& homing(uint8_t index) const override { return homing_.at(index); }

    const motor_interface::motor_gains_t& gains(uint8_t index) const override { return gains_.at(index); }

    void set_homing_offset(uint8_t index) override;

private:
    using Clock = std::chrono::steady_clock;

    bool fresh(Clock::time_point now) const;

    rclcpp::Node& node_;

    const std::chrono::duration<double> state_timeout_;

    const std::chrono::duration<double> service_timeout_;

    rclcpp::Publisher<msg::MotorCommands>::SharedPtr pub_;

    rclcpp::Subscription<msg::MotorStates>::SharedPtr sub_;

    rclcpp::Client<srv::GetMotorInfo>::SharedPtr info_client_;

    rclcpp::Client<srv::SetHomingOffset>::SharedPtr offset_client_;

    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr stop_client_;

    std::size_t number_of_motors_{0};

    std::array<motor_interface::motor_homing_t, motor_interface::MAX_MOTORS> homing_{};

    std::array<motor_interface::motor_gains_t, motor_interface::MAX_MOTORS> gains_{};

    mutable std::mutex mutex_;

    motor_interface::motor_state_t state_[motor_interface::MAX_MOTORS]{};

    bool have_state_{false};

    bool bus_running_{false};

    bool bus_comm_fault_{false};

    Clock::time_point state_time_{};
};

class RosImuIO : public robot_io::ImuIO {
public:
    // indices: the IMUs (sensor.yaml index) this controller reads
    RosImuIO(rclcpp::Node& node, const std::vector<uint8_t>& indices, double wait_timeout_s);

    // Waits until every IMU has sent a sample (throws after wait_timeout_s): the robot class reads them right away.
    void start() override;

    void stop() override {}

    bool has_imu(uint8_t index) const override { return imus_.count(index) != 0; }

    void read(uint8_t index, sensor_interface::imu_data_t& data) override;

    // Sends the request and returns at once (the call blocks the IMU for a moment; the reply is logged).
    bool no_rotation_update(uint8_t index, uint16_t seconds) override;

private:
    struct Imu {
        rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr data_sub;
        rclcpp::Subscription<sensor_msgs::msg::Temperature>::SharedPtr temperature_sub;
        sensor_interface::imu_data_t data{};
        bool have{false};
    };

    rclcpp::Node& node_;

    const std::chrono::duration<double> wait_timeout_;

    rclcpp::Client<srv::NoRotationUpdate>::SharedPtr no_rotation_client_;

    mutable std::mutex mutex_;

    std::map<uint8_t, Imu> imus_;
};

class RosJoyIO : public robot_io::JoyIO {
public:
    RosJoyIO(rclcpp::Node& node, double timeout_s);

    void start() override {}

    void stop() override {}

    void read(joy_interface::joy_data_t& data) override;

    bool connected() const override;

private:
    using Clock = std::chrono::steady_clock;

    const std::chrono::duration<double> timeout_;

    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr sub_;

    mutable std::mutex mutex_;

    joy_interface::joy_data_t data_{};

    bool have_{false};

    Clock::time_point time_{};
};

} // namespace humanoid_controller

#endif // HUMANOID_CONTROLLER_ROS_ROBOT_IO_HPP_
