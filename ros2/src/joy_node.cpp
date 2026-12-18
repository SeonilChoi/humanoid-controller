// joy node: the physical pad (joy/joy_handler, the type in the pad yaml) -> sensor_msgs/Joy on joy/state.
// Publishes only while the pad is connected, so a controller reads a lost pad (or a stalled node) as a stale topic.
//
// Parameters:
//   config_file      pad yaml (type / device / period / axis_layout), e.g. config/robot/<robot>/joy.yaml
//   publish_rate_hz  100

#include <chrono>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/joy.hpp>

#include "humanoid_controller/joy_layout.hpp"
#include "humanoid_controller/topics.hpp"
#include "joy/joy_handler.hpp"
#include "robot/core/optional_calls.hpp"

namespace humanoid_controller {

class JoyNode : public rclcpp::Node {
public:
    explicit JoyNode(const rclcpp::NodeOptions& options) : rclcpp::Node("joy", options) {
        const auto config_file = declare_parameter<std::string>("config_file", "");
        const double rate = declare_parameter<double>("publish_rate_hz", 100.0);
        if (config_file.empty()) throw std::runtime_error("[joy] parameter config_file is empty.");
        if (rate <= 0.0) throw std::runtime_error("[joy] publish_rate_hz must be > 0.");

        handler_ = std::make_unique<joy_handler::JoyHandler>(config_file);
        handler_->start();
        pub_ = create_publisher<sensor_msgs::msg::Joy>(topics::kJoy, topics::data_qos());
        timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this] { publish(); });
        RCLCPP_INFO(get_logger(), "pad from %s", config_file.c_str());
    }

    ~JoyNode() override {
        timer_.reset();
        if (handler_) handler_->stop();
    }

private:
    void publish() {
        const bool connected = robot_io::connected_of(*handler_);
        if (connected != was_connected_) {
            RCLCPP_INFO(get_logger(), "pad %s", connected ? "connected" : "lost");
            was_connected_ = connected;
        }
        if (!connected) return;   // stale topic = pad lost
        joy_interface::joy_data_t d{};
        handler_->read(d);
        auto m = std::make_unique<sensor_msgs::msg::Joy>();
        m->header.stamp = now();
        joy_layout::to_msg(d, *m);
        pub_->publish(std::move(m));
    }

    std::unique_ptr<joy_handler::JoyHandler> handler_;

    rclcpp::Publisher<sensor_msgs::msg::Joy>::SharedPtr pub_;

    rclcpp::TimerBase::SharedPtr timer_;

    bool was_connected_{false};
};

} // namespace humanoid_controller

RCLCPP_COMPONENTS_REGISTER_NODE(humanoid_controller::JoyNode)
