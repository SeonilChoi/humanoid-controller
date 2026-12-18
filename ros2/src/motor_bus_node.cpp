// motor_bus node: every motor master in a motor yaml (motor/motor_manager) on one node.
//   sub  motor_bus/commands         MotorCommands -> MotorManager::write (the bus threads keep sending the last one)
//   pub  motor_bus/states           MotorStates at state_rate_hz (positions, velocities, torques, temperatures,
//                                   errors, running, comm_fault)
//   srv  motor_bus/get_info         homing settings and PD gains from the yaml
//   srv  motor_bus/set_homing_offset
//   srv  motor_bus/stop             MotorManager::stop (bus threads end, masters shut down), as the plain programs do
//                                   on exit; for the rest of the node's life (restart the launch to run again)
// The bus behaves as in the plain executables: commands are applied as they arrive, there is no command timeout here
// (the safety board / motor drivers handle a silent controller).
//
// Parameters:
//   config_file    motor yaml, e.g. config/robot/<robot>/motor.yaml (read only)
//   state_rate_hz  500

#include <algorithm>
#include <chrono>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "humanoid_controller/msg/motor_commands.hpp"
#include "humanoid_controller/msg/motor_states.hpp"
#include "humanoid_controller/srv/get_motor_info.hpp"
#include "humanoid_controller/srv/set_homing_offset.hpp"
#include "humanoid_controller/topics.hpp"
#include "motor/core/motor_interface.hpp"
#include "motor/motor_manager.hpp"
#include "robot/core/optional_calls.hpp"

namespace humanoid_controller {

class MotorBusNode : public rclcpp::Node {
public:
    explicit MotorBusNode(const rclcpp::NodeOptions& options) : rclcpp::Node("motor_bus", options) {
        const auto config_file = declare_parameter<std::string>("config_file", "");
        const double rate = declare_parameter<double>("state_rate_hz", 500.0);
        if (config_file.empty()) throw std::runtime_error("[motor_bus] parameter config_file is empty.");
        if (rate <= 0.0) throw std::runtime_error("[motor_bus] state_rate_hz must be > 0.");

        manager_ = std::make_unique<motor_manager::MotorManager>(config_file);
        n_ = static_cast<std::size_t>(std::min(manager_->number_of_motors(), static_cast<int>(motor_interface::MAX_MOTORS)));
        manager_->start();

        state_pub_ = create_publisher<msg::MotorStates>(topics::kMotorStates, topics::data_qos());
        command_sub_ = create_subscription<msg::MotorCommands>(
            topics::kMotorCommands, topics::data_qos(), [this](msg::MotorCommands::ConstSharedPtr m) { on_command(*m); });
        info_srv_ = create_service<srv::GetMotorInfo>(
            topics::kMotorGetInfo, [this](const std::shared_ptr<srv::GetMotorInfo::Request>,
                                          std::shared_ptr<srv::GetMotorInfo::Response> r) { on_info(*r); });
        offset_srv_ = create_service<srv::SetHomingOffset>(
            topics::kMotorSetHomingOffset, [this](const std::shared_ptr<srv::SetHomingOffset::Request> q,
                                                  std::shared_ptr<srv::SetHomingOffset::Response> r) {
                if (q->index >= n_) {
                    r->success = false;
                    r->message = "no motor with index " + std::to_string(q->index);
                    return;
                }
                manager_->set_homing_offset(q->index);
                r->success = true;
            });
        stop_srv_ = create_service<std_srvs::srv::Trigger>(
            topics::kMotorStop, [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                                       std::shared_ptr<std_srvs::srv::Trigger::Response> r) {
                manager_->stop();
                RCLCPP_INFO(get_logger(), "motor bus stopped");
                r->success = true;
            });
        timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this] { publish_states(); });
        RCLCPP_INFO(get_logger(), "%zu motors from %s", n_, config_file.c_str());
    }

    ~MotorBusNode() override {
        timer_.reset();
        if (manager_) manager_->stop();
    }

private:
    void on_command(const msg::MotorCommands& m) {
        motor_interface::motor_command_t c[motor_interface::MAX_MOTORS]{};
        const std::size_t n = std::min(n_, m.position.size());
        for (std::size_t i = 0; i < n; ++i) {
            c[i].position = m.position[i];
            c[i].velocity = i < m.velocity.size() ? m.velocity[i] : 0.0;
            c[i].torque = i < m.torque.size() ? m.torque[i] : 0.0;
            c[i].kp = i < m.kp.size() ? m.kp[i] : 0.0;
            c[i].kd = i < m.kd.size() ? m.kd[i] : 0.0;
        }
        manager_->write(c);
    }

    void publish_states() {
        motor_interface::motor_state_t s[motor_interface::MAX_MOTORS]{};
        manager_->read(s);
        auto m = std::make_unique<msg::MotorStates>();
        m->stamp = now();
        m->running = manager_->is_running();
        m->comm_fault = robot_io::comm_fault_of(*manager_);
        m->position.resize(n_);
        m->velocity.resize(n_);
        m->torque.resize(n_);
        m->temperature.resize(n_);
        m->error.resize(n_);
        for (std::size_t i = 0; i < n_; ++i) {
            m->position[i] = s[i].position;
            m->velocity[i] = s[i].velocity;
            m->torque[i] = s[i].torque;
            m->temperature[i] = s[i].temperature;
            m->error[i] = s[i].error;
        }
        state_pub_->publish(std::move(m));
    }

    void on_info(srv::GetMotorInfo::Response& r) const {
        r.number_of_motors = static_cast<uint8_t>(n_);
        r.homing.resize(n_);
        r.kp.resize(n_);
        r.kd.resize(n_);
        for (std::size_t i = 0; i < n_; ++i) {
            const auto& h = manager_->homing(static_cast<uint8_t>(i));
            auto& o = r.homing[i];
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
            r.kp[i] = manager_->gains(static_cast<uint8_t>(i)).kp;
            r.kd[i] = manager_->gains(static_cast<uint8_t>(i)).kd;
        }
    }

    std::unique_ptr<motor_manager::MotorManager> manager_;

    std::size_t n_{0};

    rclcpp::Publisher<msg::MotorStates>::SharedPtr state_pub_;

    rclcpp::Subscription<msg::MotorCommands>::SharedPtr command_sub_;

    rclcpp::Service<srv::GetMotorInfo>::SharedPtr info_srv_;

    rclcpp::Service<srv::SetHomingOffset>::SharedPtr offset_srv_;

    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_srv_;

    rclcpp::TimerBase::SharedPtr timer_;
};

} // namespace humanoid_controller

RCLCPP_COMPONENTS_REGISTER_NODE(humanoid_controller::MotorBusNode)
