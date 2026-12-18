#ifndef ROBOT_CORE_ROBOT_HPP_
#define ROBOT_CORE_ROBOT_HPP_

#include <memory>
#include <string>
#include <vector>
#include <cstdint>

#include <yaml-cpp/yaml.h>

#include "robot/core/robot_io.hpp"

#include "motor/core/motor_interface.hpp"
#include "robot/core/kinematics.hpp"
#include "robot/core/controller.hpp"

namespace robot {

struct motor_config_t {
    uint8_t index;
    std::string name;
};

struct sensor_config_t {
    uint8_t index;
    std::string name;
    std::string frame;
    std::vector<double> translation;
    std::vector<double> orientation;
};

struct foot_config_t {
    std::string name;
    std::vector<double> offset;
};

class Robot {
public:
    // Hardware in this process (plain executables): the managers named in the robot yaml.
    // sensors_only: open the sensors only; the motor ports and the joystick are never opened.
    explicit Robot(const std::string& config_file, bool sensors_only = false)
    : config_file_(config_file), sensors_only_(sensors_only) {
        load(config_file);

        if (!sensors_only_) {
            motor_io_ = std::make_unique<robot_io::DirectMotorIO>(motor_manager_config_file_);
        }

        imu_io_ = std::make_unique<robot_io::DirectImuIO>(sensor_manager_config_file_);

        if (!sensors_only_) {
            joy_io_ = std::make_unique<robot_io::DirectJoyIO>(joy_handler_config_file_);
        }

        kinematics_ = std::make_unique<kinematics::Kinematics>(urdf_file_);
    }

    // Hardware behind other components (ROS 2 hardware nodes, ros2/): the caller supplies the IO. The manager config
    // files named in the robot yaml are not opened here. No motors in 'io' = sensors only.
    Robot(const std::string& config_file, robot_io::RobotIO io)
    : config_file_(config_file), sensors_only_(io.motors == nullptr) {
        load(config_file);

        motor_io_ = std::move(io.motors);

        imu_io_ = std::move(io.imus);

        joy_io_ = std::move(io.joy);

        if (!imu_io_) {
            throw std::runtime_error("[Robot::Robot] No IMU IO.");
        }

        kinematics_ = std::make_unique<kinematics::Kinematics>(urdf_file_);
    }

    virtual ~Robot() {
        if (controller_) controller_->shutdown();
    }

    void start() {
        if (motor_io_) motor_io_->start();
        imu_io_->start();
        if (joy_io_) joy_io_->start();
    }

    void stop() {
        if (motor_io_) motor_io_->stop();
        imu_io_->stop();
        if (joy_io_) joy_io_->stop();
    }

    bool motors_running() const { return motor_io_ && motor_io_->is_running(); }

    bool sensors_only() const { return sensors_only_; }

    virtual void initialize() = 0;

    virtual void observation() = 0;

    virtual void control() = 0;

protected:
    void load(const std::string& config_file) {
        const YAML::Node root = YAML::LoadFile(config_file);

        if (!root || !root.IsMap()) {
            throw std::runtime_error("[Robot::load] Invalid config file.");
        }
    
        name_ = root["name"].as<std::string>();
    
        motor_manager_config_file_ = root["motor_manager_config_file"].as<std::string>();
    
        sensor_manager_config_file_ = root["sensor_manager_config_file"].as<std::string>();
    
        joy_handler_config_file_ = root["joy_handler_config_file"].as<std::string>();
    
        urdf_file_ = root["urdf_file"].as<std::string>();
    
        model_file_ = root["model_file"].as<std::string>();
    
        const YAML::Node motors = root["motors"];
    
        if (!motors || !motors.IsSequence()) {
            throw std::runtime_error("[Robot::load] Invalid motors.");
        }
    
        for (const auto& motor : motors) {
            motor_config_t config;
    
            config.index = static_cast<uint8_t>(motor["index"].as<unsigned int>());
            config.name = motor["name"].as<std::string>();
    
            motors_.push_back(config);
        }
    
        const YAML::Node sensors = root["sensors"];
    
        if (!sensors || !sensors.IsSequence()) {
            throw std::runtime_error("[Robot::load] Invalid sensors.");
        }
    
        for (const auto& sensor : sensors) {
            sensor_config_t config;
    
            config.index = static_cast<uint8_t>(sensor["index"].as<unsigned int>());
            config.name = sensor["name"].as<std::string>();
            config.frame = sensor["frame"].as<std::string>();
            config.translation = sensor["translation"].as<std::vector<double>>();
            config.orientation = sensor["orientation"].as<std::vector<double>>();
            
            sensors_.push_back(config);
        }
    
        const YAML::Node foots = root["foots"];
    
        if (!foots || !foots.IsSequence()) {
            throw std::runtime_error("[Robot::load] Invalid foots.");
        }
    
        for (const auto& foot : foots) {
            foot_config_t config;
    
            config.name = foot["name"].as<std::string>();
            config.offset = foot["offset"].as<std::vector<double>>();
    
            foots_.push_back(config);
        }
    }

    std::unique_ptr<robot_io::MotorIO> motor_io_;   // null when sensors only

    std::unique_ptr<robot_io::ImuIO> imu_io_;

    std::unique_ptr<robot_io::JoyIO> joy_io_;       // null when sensors only

    std::unique_ptr<kinematics::Kinematics> kinematics_;

    std::unique_ptr<controller::Controller> controller_;

    std::string name_;

    std::string motor_manager_config_file_;

    std::string sensor_manager_config_file_;

    std::string joy_handler_config_file_;

    std::string urdf_file_;

    std::string model_file_;

    std::vector<motor_config_t> motors_;

    std::vector<sensor_config_t> sensors_;

    std::vector<foot_config_t> foots_;

    std::vector<double> observation_;

    std::vector<double> action_;

    motor_interface::motor_command_t motor_command_[motor_interface::MAX_MOTORS]{};

private:
    const std::string config_file_;

    const bool sensors_only_;
};

} // namespace robot

#endif // ROBOT_CORE_ROBOT_HPP_