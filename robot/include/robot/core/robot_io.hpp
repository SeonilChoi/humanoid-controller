#ifndef ROBOT_CORE_ROBOT_IO_HPP_
#define ROBOT_CORE_ROBOT_IO_HPP_

// What a robot class needs from the hardware, as three small interfaces:
//   MotorIO  motor bus: commands, states, homing / gains from motor.yaml, homing offset
//   ImuIO    IMUs by sensor index (sensor.yaml)
//   JoyIO    the physical pad
// Two implementations:
//   robot_io::Direct*IO (this file)                 the hardware libraries in this process (plain executables)
//   humanoid_controller::Ros*IO (ros2/, ROS 2 only) the topics and services of the hardware nodes
// The robot class (robot/core/robot.hpp) only sees these interfaces, so the same control code runs in both.

#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include "motor/core/motor_interface.hpp"
#include "motor/motor_manager.hpp"
#include "sensor/core/imu.hpp"
#include "sensor/core/sensor_interface.hpp"
#include "sensor/sensor_manager.hpp"
#include "joy/core/joy_interface.hpp"
#include "joy/joy_handler.hpp"
#include "robot/core/optional_calls.hpp"

namespace robot_io {

class MotorIO {
public:
    virtual ~MotorIO() = default;

    virtual void start() = 0;

    virtual void stop() = 0;

    // command / state arrays have motor_interface::MAX_MOTORS entries, index = motor id - 1
    virtual void write(const motor_interface::motor_command_t* command) = 0;

    virtual void read(motor_interface::motor_state_t* status) = 0;

    virtual bool is_running() const = 0;

    // link fault (a master update failed or a motor stopped answering); false where the library cannot tell
    virtual bool comm_fault() const = 0;

    virtual const motor_interface::motor_homing_t& homing(uint8_t index) const = 0;

    virtual const motor_interface::motor_gains_t& gains(uint8_t index) const = 0;

    // homing: the current position of motor 'index' becomes its homing offset (motor.yaml homing_offset)
    virtual void set_homing_offset(uint8_t index) = 0;
};

class ImuIO {
public:
    virtual ~ImuIO() = default;

    virtual void start() = 0;

    virtual void stop() = 0;

    // sensor 'index' exists and is an IMU
    virtual bool has_imu(uint8_t index) const = 0;

    // latest sample of IMU 'index'; throws if there is no such IMU
    virtual void read(uint8_t index, sensor_interface::imu_data_t& data) = 0;

    // gyro bias estimation while the robot is held still; false if the IMU has no such update
    virtual bool no_rotation_update(uint8_t index, uint16_t seconds) = 0;
};

class JoyIO {
public:
    virtual ~JoyIO() = default;

    virtual void start() = 0;

    virtual void stop() = 0;

    // a lost pad reads as released (all zero)
    virtual void read(joy_interface::joy_data_t& data) = 0;

    virtual bool connected() const = 0;
};

// The hardware a robot class gets. A null motors / joy = sensors only (no motor port, no pad).
struct RobotIO {
    std::unique_ptr<MotorIO> motors;
    std::unique_ptr<ImuIO> imus;
    std::unique_ptr<JoyIO> joy;
};

// ---------------------------------------------------------------------------------------------------------------------
// Direct implementations: the hardware libraries in this process.

class DirectMotorIO : public MotorIO {
public:
    explicit DirectMotorIO(const std::string& config_file) : manager_(config_file) {}

    void start() override { manager_.start(); }

    void stop() override { manager_.stop(); }

    void write(const motor_interface::motor_command_t* command) override { manager_.write(command); }

    void read(motor_interface::motor_state_t* status) override { manager_.read(status); }

    bool is_running() const override { return manager_.is_running(); }

    bool comm_fault() const override { return comm_fault_of(manager_); }

    const motor_interface::motor_homing_t& homing(uint8_t index) const override { return manager_.homing(index); }

    const motor_interface::motor_gains_t& gains(uint8_t index) const override { return manager_.gains(index); }

    void set_homing_offset(uint8_t index) override { manager_.set_homing_offset(index); }

    motor_manager::MotorManager& manager() { return manager_; }

private:
    motor_manager::MotorManager manager_;
};

class DirectImuIO : public ImuIO {
public:
    explicit DirectImuIO(const std::string& config_file) : manager_(config_file) {}

    void start() override { manager_.start(); }

    void stop() override { manager_.stop(); }

    bool has_imu(uint8_t index) const override {
        try {
            manager_.sensor<sensor_interface::Imu>(index);
            return true;
        } catch (const std::exception&) {
            return false;
        }
    }

    void read(uint8_t index, sensor_interface::imu_data_t& data) override {
        manager_.sensor<sensor_interface::Imu>(index).read(data);
    }

    bool no_rotation_update(uint8_t index, uint16_t seconds) override {
        return no_rotation_update_of(manager_.sensor<sensor_interface::Imu>(index), seconds);
    }

    sensor_manager::SensorManager& manager() { return manager_; }

private:
    mutable sensor_manager::SensorManager manager_;   // sensor<T>() is not const
};

class DirectJoyIO : public JoyIO {
public:
    explicit DirectJoyIO(const std::string& config_file) : handler_(config_file) {}

    void start() override { handler_.start(); }

    void stop() override { handler_.stop(); }

    void read(joy_interface::joy_data_t& data) override { handler_.read(data); }

    bool connected() const override { return connected_of(handler_); }

private:
    joy_handler::JoyHandler handler_;
};

} // namespace robot_io

#endif // ROBOT_CORE_ROBOT_IO_HPP_
