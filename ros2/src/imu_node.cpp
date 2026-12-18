// imu node: every IMU in a sensor yaml (sensor/sensor_manager) on one node.
//   pub  imu/imu_<index>/data         sensor_msgs/Imu (orientation = sensor to world, gyro rad/s, specific force m/s^2,
//                                     sensor frame) at publish_rate_hz, the latest sample each time
//   pub  imu/imu_<index>/temperature  sensor_msgs/Temperature (deg C)
//   srv  imu/no_rotation_update       gyro bias estimation while held still (false where the IMU has none)
// The node republishes the latest sample: when a sensor stops delivering, its values stop changing, which the
// controllers already treat as "IMU lost".
//
// Parameters:
//   config_file      sensor yaml, e.g. config/robot/<robot>/sensor.yaml (read only)
//   publish_rate_hz  500 (the plain executables read the 1 kHz sensor thread directly; at 500 Hz the sample the
//                    controller sees is at most ~2 ms old)

#include <chrono>
#include <map>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/temperature.hpp>
#include <yaml-cpp/yaml.h>

#include "humanoid_controller/srv/no_rotation_update.hpp"
#include "humanoid_controller/topics.hpp"
#include "robot/core/optional_calls.hpp"
#include "sensor/core/imu.hpp"
#include "sensor/core/sensor_interface.hpp"
#include "sensor/sensor_manager.hpp"

namespace humanoid_controller {

class ImuNode : public rclcpp::Node {
public:
    explicit ImuNode(const rclcpp::NodeOptions& options) : rclcpp::Node("imu", options) {
        const auto config_file = declare_parameter<std::string>("config_file", "");
        const double rate = declare_parameter<double>("publish_rate_hz", 500.0);
        if (config_file.empty()) throw std::runtime_error("[imu] parameter config_file is empty.");
        if (rate <= 0.0) throw std::runtime_error("[imu] publish_rate_hz must be > 0.");

        manager_ = std::make_unique<sensor_manager::SensorManager>(config_file);
        // the IMUs of the yaml (index list read here; the manager has no listing on every branch)
        for (const auto& s : YAML::LoadFile(config_file)["sensors"]) {
            const auto index = static_cast<uint8_t>(s["index"].as<unsigned int>());
            if (s["sensor"].as<std::string>() != "imu") continue;
            try {
                manager_->sensor<sensor_interface::Imu>(index);
            } catch (const std::exception&) {
                RCLCPP_WARN(get_logger(), "sensor %u is not a known IMU type, skipped", static_cast<unsigned>(index));
                continue;
            }
            Out& o = out_[index];
            o.frame_id = "imu_" + std::to_string(index);
            o.data = create_publisher<sensor_msgs::msg::Imu>(topics::imu_data(index), topics::data_qos());
            o.temperature = create_publisher<sensor_msgs::msg::Temperature>(topics::imu_temperature(index),
                                                                             topics::data_qos());
        }
        manager_->start();

        no_rotation_srv_ = create_service<srv::NoRotationUpdate>(
            topics::kImuNoRotationUpdate, [this](const std::shared_ptr<srv::NoRotationUpdate::Request> q,
                                                 std::shared_ptr<srv::NoRotationUpdate::Response> r) {
                if (out_.count(q->index) == 0) {
                    r->success = false;
                    r->message = "no IMU with index " + std::to_string(q->index);
                    return;
                }
                r->success = robot_io::no_rotation_update_of(manager_->sensor<sensor_interface::Imu>(q->index),
                                                             q->seconds);
                if (!r->success) r->message = "this IMU has no no-rotation update";
            });
        timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this] { publish(); });
        RCLCPP_INFO(get_logger(), "%zu IMU(s) from %s", out_.size(), config_file.c_str());
    }

    ~ImuNode() override {
        timer_.reset();
        if (manager_) manager_->stop();
    }

private:
    struct Out {
        std::string frame_id;
        rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr data;
        rclcpp::Publisher<sensor_msgs::msg::Temperature>::SharedPtr temperature;
    };

    void publish() {
        const auto stamp = now();
        for (auto& [index, o] : out_) {
            sensor_interface::imu_data_t d{};
            manager_->sensor<sensor_interface::Imu>(index).read(d);
            auto m = std::make_unique<sensor_msgs::msg::Imu>();
            m->header.stamp = stamp;
            m->header.frame_id = o.frame_id;
            m->orientation.w = d.orientation[0];
            m->orientation.x = d.orientation[1];
            m->orientation.y = d.orientation[2];
            m->orientation.z = d.orientation[3];
            m->angular_velocity.x = d.angular_velocity[0];
            m->angular_velocity.y = d.angular_velocity[1];
            m->angular_velocity.z = d.angular_velocity[2];
            m->linear_acceleration.x = d.linear_acceleration[0];
            m->linear_acceleration.y = d.linear_acceleration[1];
            m->linear_acceleration.z = d.linear_acceleration[2];
            o.data->publish(std::move(m));
            auto t = std::make_unique<sensor_msgs::msg::Temperature>();
            t->header.stamp = stamp;
            t->header.frame_id = o.frame_id;
            t->temperature = d.temperature;
            o.temperature->publish(std::move(t));
        }
    }

    std::unique_ptr<sensor_manager::SensorManager> manager_;

    std::map<uint8_t, Out> out_;

    rclcpp::Service<srv::NoRotationUpdate>::SharedPtr no_rotation_srv_;

    rclcpp::TimerBase::SharedPtr timer_;
};

} // namespace humanoid_controller

RCLCPP_COMPONENTS_REGISTER_NODE(humanoid_controller::ImuNode)
