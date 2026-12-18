// safety_link node: the ESP32 safety board's serial link (hardware/safety SafetyLink) on its own node.
//   sub  safety_link/host_state  SafetyHostState from the controller, one per controller tick
//   pub  safety_link/status      SafetyStatus at status_rate_hz
// Heartbeat: the HOST_CMD counter advances only when a SafetyHostState with a new tick arrives (SafetyLink::feed),
// so it stops when the controller's loop stops, even though this node keeps running. When the host state stops
// arriving for host_state_timeout, the power request is dropped as well. The ESP32 then opens the motor contactor
// on its own (counter stalled > hb_timeout); that chain is hardware and does not depend on ROS messaging.
//
// Parameters:
//   config_file          safety_link.yaml (read only), e.g. config/robot/ARTI-H1/safety_link.yaml
//   host_state_timeout   0.1 s
//   status_rate_hz       100

#include <chrono>
#include <cstring>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "humanoid_controller/msg/safety_host_state.hpp"
#include "humanoid_controller/ros_safety_io.hpp"
#include "humanoid_controller/topics.hpp"
#include "humanoid_interfaces/msg/safety_status.hpp"
#include "safety/safety_link.hpp"
#include "safety/safety_proto.hpp"

namespace humanoid_controller {

class SafetyLinkNode : public rclcpp::Node {
public:
    explicit SafetyLinkNode(const rclcpp::NodeOptions& options) : rclcpp::Node("safety_link", options) {
        const auto config_file = declare_parameter<std::string>("config_file", "");
        host_state_timeout_ = std::chrono::duration<double>(declare_parameter<double>("host_state_timeout", 0.1));
        const double rate = declare_parameter<double>("status_rate_hz", 100.0);
        if (config_file.empty()) throw std::runtime_error("[safety_link] parameter config_file is empty.");
        if (rate <= 0.0) throw std::runtime_error("[safety_link] status_rate_hz must be > 0.");

        link_ = std::make_unique<safety::SafetyLink>(safety::load_safety_link_config(config_file));
        link_->start();   // HOST_HELLO / HOST_CMD without power request until the controller asks

        status_pub_ =
            create_publisher<humanoid_interfaces::msg::SafetyStatus>(topics::kSafetyStatus, topics::data_qos());
        host_sub_ = create_subscription<msg::SafetyHostState>(
            topics::kSafetyHostState, topics::data_qos(),
            [this](msg::SafetyHostState::ConstSharedPtr m) { on_host_state(*m); });
        timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this] { on_timer(); });
        RCLCPP_INFO(get_logger(), "ESP32 safety link on %s (%s)", link_->config().device.c_str(), config_file.c_str());
    }

    ~SafetyLinkNode() override {
        timer_.reset();
        if (link_) link_->stop();   // power request off, port closed
    }

private:
    using Clock = std::chrono::steady_clock;

    void on_host_state(const msg::SafetyHostState& m) {
        const bool first = !fresh_;
        host_time_ = Clock::now();
        fresh_ = true;
        if (first || m.tick != last_tick_) link_->feed();   // one feed per controller tick
        last_tick_ = m.tick;
        link_->set_host_state(m.mode, m.power_req, m.soft_estop, m.stood);
        last_mode_ = m.mode;
        if (first) {
            // a (re)started controller: take its counters as they are, act on changes only
            rearm_seq_ = m.rearm_request_seq;
            tof_cal_seq_ = m.tof_cal_request_seq;
            RCLCPP_INFO(get_logger(), "controller host state arriving");
            return;
        }
        if (m.rearm_request_seq != rearm_seq_) {
            rearm_seq_ = m.rearm_request_seq;
            const char* why = nullptr;
            if (link_->request_rearm(m.estop_latched, &why)) {
                RCLCPP_INFO(get_logger(), "re-arm requested");
            } else {
                RCLCPP_WARN(get_logger(), "re-arm refused: %s", why ? why : "?");
            }
        }
        if (m.tof_cal_request_seq != tof_cal_seq_) {
            tof_cal_seq_ = m.tof_cal_request_seq;
            link_->request_tof_cal();
            RCLCPP_INFO(get_logger(), "ToF floor calibration requested");
        }
    }

    void on_timer() {
        if (fresh_ && Clock::now() - host_time_ > host_state_timeout_) {
            fresh_ = false;
            link_->set_host_state(last_mode_, false, false, false);   // no power request without a live controller
            RCLCPP_WARN(get_logger(), "controller host state stopped: power request off");
        }
        const safety::LinkView v = link_->view();
        auto m = std::make_unique<humanoid_interfaces::msg::SafetyStatus>();
        m->stamp = now();
        m->port_open = v.port_open;
        m->hello_seen = v.hello_seen;
        m->compatible = v.compatible;
        m->proto_major = v.hello.proto_major;
        m->proto_minor = v.hello.proto_minor;
        m->fw_major = v.hello.fw_major;
        m->fw_minor = v.hello.fw_minor;
        m->fw_patch = v.hello.fw_patch;
        m->git_hash = std::string(v.hello.git_hash, strnlen(v.hello.git_hash, sizeof(v.hello.git_hash)));
        m->reset_reason = v.hello.reset_reason;
        m->have_status = v.have_status;
        m->status_age_ms = v.status_age_ms;
        m->state = v.status.state;
        m->trip_reason = v.status.trip_reason;
        m->faults = v.status.faults;
        m->stop_flags = v.status.stop_flags;
        m->coil = v.status.coil;
        m->motor_mv = v.status.motor_mv;
        m->tof_min_mm = v.status.tof_min_mm;
        m->tof_age_ms = v.status.tof_age_ms;
        m->uptime_ms = v.status.uptime_ms;
        m->crc_errors = v.crc_errors;
        m->host_state_fresh = fresh_;
        status_pub_->publish(std::move(m));
    }

    std::unique_ptr<safety::SafetyLink> link_;

    std::chrono::duration<double> host_state_timeout_{0.1};

    rclcpp::Publisher<humanoid_interfaces::msg::SafetyStatus>::SharedPtr status_pub_;

    rclcpp::Subscription<msg::SafetyHostState>::SharedPtr host_sub_;

    rclcpp::TimerBase::SharedPtr timer_;

    bool fresh_{false};

    Clock::time_point host_time_{};

    uint32_t last_tick_{0};

    uint8_t last_mode_{MODE_JOYSTICK};

    uint32_t rearm_seq_{0};

    uint32_t tof_cal_seq_{0};
};

} // namespace humanoid_controller

RCLCPP_COMPONENTS_REGISTER_NODE(humanoid_controller::SafetyLinkNode)
