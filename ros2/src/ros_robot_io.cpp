#include "humanoid_controller/ros_robot_io.hpp"

#include <algorithm>
#include <stdexcept>
#include <string>
#include <thread>

#include "humanoid_controller/joy_layout.hpp"
#include "humanoid_controller/topics.hpp"

namespace humanoid_controller {

// ---------------------------------------------------------------------------------------------------------------------
// RosMotorIO

RosMotorIO::RosMotorIO(rclcpp::Node& node, double state_timeout_s, double service_timeout_s)
    : node_(node), state_timeout_(state_timeout_s), service_timeout_(service_timeout_s) {
    pub_ = node.create_publisher<msg::MotorCommands>(topics::kMotorCommands, topics::data_qos());
    sub_ = node.create_subscription<msg::MotorStates>(
        topics::kMotorStates, topics::data_qos(), [this](msg::MotorStates::ConstSharedPtr m) {
            std::lock_guard<std::mutex> lock(mutex_);
            const std::size_t n = std::min<std::size_t>(m->position.size(), motor_interface::MAX_MOTORS);
            for (std::size_t i = 0; i < n; ++i) {
                state_[i].position = m->position[i];
                state_[i].velocity = i < m->velocity.size() ? m->velocity[i] : 0.0;
                state_[i].torque = i < m->torque.size() ? m->torque[i] : 0.0;
                state_[i].temperature = i < m->temperature.size() ? m->temperature[i] : 0.0;
                state_[i].error = i < m->error.size() ? m->error[i] : 0;
            }
            bus_running_ = m->running;
            bus_comm_fault_ = m->comm_fault;
            have_state_ = true;
            state_time_ = Clock::now();
        });
    info_client_ = node.create_client<srv::GetMotorInfo>(topics::kMotorGetInfo);
    offset_client_ = node.create_client<srv::SetHomingOffset>(topics::kMotorSetHomingOffset);
    stop_client_ = node.create_client<std_srvs::srv::Trigger>(topics::kMotorStop);
}

void RosMotorIO::stop() {
    try {
        if (!stop_client_->service_is_ready()) {
            RCLCPP_WARN(node_.get_logger(), "%s not available; the motor bus keeps its last command", topics::kMotorStop);
            return;
        }
        auto future = stop_client_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
        if (future.wait_for(service_timeout_) != std::future_status::ready) {
            stop_client_->remove_pending_request(future);
            RCLCPP_WARN(node_.get_logger(), "%s did not answer", topics::kMotorStop);
        }
    } catch (const std::exception& e) {
        RCLCPP_WARN(node_.get_logger(), "%s failed: %s", topics::kMotorStop, e.what());
    }
}

bool RosMotorIO::wait_for_info(const std::function<bool()>& keep_running) {
    while (keep_running()) {
        if (!info_client_->wait_for_service(std::chrono::milliseconds(500))) {
            RCLCPP_INFO_THROTTLE(node_.get_logger(), *node_.get_clock(), 5000, "waiting for %s ...", topics::kMotorGetInfo);
            continue;
        }
        auto future = info_client_->async_send_request(std::make_shared<srv::GetMotorInfo::Request>());
        if (future.wait_for(service_timeout_) != std::future_status::ready) {
            info_client_->remove_pending_request(future);
            RCLCPP_WARN(node_.get_logger(), "%s did not answer, retrying", topics::kMotorGetInfo);
            continue;
        }
        const auto r = future.get();
        number_of_motors_ = std::min<std::size_t>(r->number_of_motors, motor_interface::MAX_MOTORS);
        for (std::size_t i = 0; i < number_of_motors_ && i < r->homing.size(); ++i) {
            const auto& h = r->homing[i];
            auto& o = homing_[i];
            o.direction = h.direction;
            o.offset = h.offset;
            o.velocity = h.velocity;
            o.kp = h.kp;
            o.kd = h.kd;
            o.zero_kp = h.zero_kp;
            o.zero_kd = h.zero_kd;
            o.hold_kp = h.hold_kp;
            o.hold_kd = h.hold_kd;
            o.torque_threshold = h.torque_threshold;
            o.velocity_threshold = h.velocity_threshold;
        }
        for (std::size_t i = 0; i < number_of_motors_; ++i) {
            gains_[i].kp = i < r->kp.size() ? r->kp[i] : 0.0;
            gains_[i].kd = i < r->kd.size() ? r->kd[i] : 0.0;
        }
        RCLCPP_INFO(node_.get_logger(), "motor bus: %zu motors", number_of_motors_);
        return true;
    }
    return false;
}

void RosMotorIO::write(const motor_interface::motor_command_t* command) {
    auto m = std::make_unique<msg::MotorCommands>();
    m->stamp = node_.now();
    const std::size_t n = number_of_motors_ > 0 ? number_of_motors_ : motor_interface::MAX_MOTORS;
    m->position.resize(n);
    m->velocity.resize(n);
    m->torque.resize(n);
    m->kp.resize(n);
    m->kd.resize(n);
    for (std::size_t i = 0; i < n; ++i) {
        m->position[i] = command[i].position;
        m->velocity[i] = command[i].velocity;
        m->torque[i] = command[i].torque;
        m->kp[i] = command[i].kp;
        m->kd[i] = command[i].kd;
    }
    try {
        pub_->publish(std::move(m));
    } catch (const std::exception& e) {
        // during shutdown the context / intra-process manager may already be gone
        RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 1000, "motor command not sent: %s", e.what());
    }
}

void RosMotorIO::read(motor_interface::motor_state_t* status) {
    std::lock_guard<std::mutex> lock(mutex_);
    for (std::size_t i = 0; i < motor_interface::MAX_MOTORS; ++i) status[i] = state_[i];
}

bool RosMotorIO::fresh(Clock::time_point now) const {
    return have_state_ && now - state_time_ <= state_timeout_;
}

bool RosMotorIO::is_running() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return fresh(Clock::now()) && bus_running_;
}

bool RosMotorIO::comm_fault() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return !fresh(Clock::now()) || bus_comm_fault_;
}

void RosMotorIO::set_homing_offset(uint8_t index) {
    auto request = std::make_shared<srv::SetHomingOffset::Request>();
    request->index = index;
    if (!offset_client_->wait_for_service(std::chrono::duration_cast<std::chrono::nanoseconds>(service_timeout_))) {
        throw std::runtime_error(std::string("[RosMotorIO] ") + topics::kMotorSetHomingOffset + " not available.");
    }
    auto future = offset_client_->async_send_request(request);
    if (future.wait_for(service_timeout_) != std::future_status::ready) {
        offset_client_->remove_pending_request(future);
        throw std::runtime_error(std::string("[RosMotorIO] ") + topics::kMotorSetHomingOffset + " timed out.");
    }
    const auto r = future.get();
    if (!r->success) throw std::runtime_error("[RosMotorIO] set_homing_offset failed: " + r->message);
}

// ---------------------------------------------------------------------------------------------------------------------
// RosImuIO

RosImuIO::RosImuIO(rclcpp::Node& node, const std::vector<uint8_t>& indices, double wait_timeout_s)
    : node_(node), wait_timeout_(wait_timeout_s) {
    for (const uint8_t index : indices) {
        Imu& imu = imus_[index];
        imu.data_sub = node.create_subscription<sensor_msgs::msg::Imu>(
            topics::imu_data(index), topics::data_qos(), [this, index](sensor_msgs::msg::Imu::ConstSharedPtr m) {
                std::lock_guard<std::mutex> lock(mutex_);
                auto& d = imus_.at(index).data;
                d.orientation[0] = m->orientation.w;
                d.orientation[1] = m->orientation.x;
                d.orientation[2] = m->orientation.y;
                d.orientation[3] = m->orientation.z;
                d.angular_velocity[0] = m->angular_velocity.x;
                d.angular_velocity[1] = m->angular_velocity.y;
                d.angular_velocity[2] = m->angular_velocity.z;
                d.linear_acceleration[0] = m->linear_acceleration.x;
                d.linear_acceleration[1] = m->linear_acceleration.y;
                d.linear_acceleration[2] = m->linear_acceleration.z;
                imus_.at(index).have = true;
            });
        imu.temperature_sub = node.create_subscription<sensor_msgs::msg::Temperature>(
            topics::imu_temperature(index), topics::data_qos(),
            [this, index](sensor_msgs::msg::Temperature::ConstSharedPtr m) {
                std::lock_guard<std::mutex> lock(mutex_);
                imus_.at(index).data.temperature = m->temperature;
            });
    }
    no_rotation_client_ = node.create_client<srv::NoRotationUpdate>(topics::kImuNoRotationUpdate);
}

void RosImuIO::start() {
    const auto deadline = std::chrono::steady_clock::now() + wait_timeout_;
    while (true) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            bool all = true;
            for (const auto& kv : imus_) all = all && kv.second.have;
            if (all) return;
        }
        if (!rclcpp::ok() || std::chrono::steady_clock::now() > deadline) {
            throw std::runtime_error("[RosImuIO] no sample from every IMU (imu node running? topics " +
                                     topics::imu_data(imus_.empty() ? 0 : imus_.begin()->first) + " ...)");
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}

void RosImuIO::read(uint8_t index, sensor_interface::imu_data_t& data) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = imus_.find(index);
    if (it == imus_.end()) throw std::runtime_error("[RosImuIO] no IMU with index " + std::to_string(index) + ".");
    data = it->second.data;
}

bool RosImuIO::no_rotation_update(uint8_t index, uint16_t seconds) {
    if (!no_rotation_client_->service_is_ready()) {
        RCLCPP_WARN(node_.get_logger(), "%s not available", topics::kImuNoRotationUpdate);
        return false;
    }
    auto request = std::make_shared<srv::NoRotationUpdate::Request>();
    request->index = index;
    request->seconds = seconds;
    auto logger = node_.get_logger();
    (void)no_rotation_client_->async_send_request(
        request, [logger](rclcpp::Client<srv::NoRotationUpdate>::SharedFuture f) {
            const auto r = f.get();
            if (r->success) {
                RCLCPP_INFO(logger, "IMU no-rotation update started");
            } else {
                RCLCPP_WARN(logger, "IMU no-rotation update refused: %s", r->message.c_str());
            }
        });
    return true;
}

// ---------------------------------------------------------------------------------------------------------------------
// RosJoyIO

RosJoyIO::RosJoyIO(rclcpp::Node& node, double timeout_s) : timeout_(timeout_s) {
    sub_ = node.create_subscription<sensor_msgs::msg::Joy>(
        topics::kJoy, topics::data_qos(), [this](sensor_msgs::msg::Joy::ConstSharedPtr m) {
            std::lock_guard<std::mutex> lock(mutex_);
            data_ = joy_layout::from_msg(*m);
            have_ = true;
            time_ = Clock::now();
        });
}

void RosJoyIO::read(joy_interface::joy_data_t& data) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (have_ && Clock::now() - time_ <= timeout_) {
        data = data_;
    } else {
        data = joy_interface::joy_data_t{};   // stale or never seen: released
    }
}

bool RosJoyIO::connected() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return have_ && Clock::now() - time_ <= timeout_;
}

} // namespace humanoid_controller
