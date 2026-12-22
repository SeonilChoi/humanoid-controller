// arti_h1_controller node: the ARTI-H1 robot class (arti_h1/, ONNX policies, state machine, stops,
// safety reactions) on the hardware nodes, plus the thin I3 interface to the gateway / behaviour side.
//
// The control loop runs in this node's own thread on a steady clock at policy.control_dt (olaf: 50 Hz):
// observation() then control() every period. It never runs in an executor
// callback. Hardware data comes through robot_io over the hardware nodes' topics (RosMotorIO / RosImuIO / RosJoyIO),
// the safety board through the safety_link node (RosSafetyIO). The ESP32 heartbeat counter advances only from this
// loop (one SafetyHostState per tick), so a hung controller stops it.
//
// I3 (humanoid_interfaces, version 1.0):
//   sub  /humanoid/joy_command        JoyCommand -> I3Arbiter (rules: i3_arbiter.hpp)
//   sub  /humanoid/gateway_heartbeat  Heartbeat  -> I3Arbiter watchdog
//   pub  /humanoid/robot_status       RobotStatus, every control tick of the main loop
//   pub  /humanoid/policy_switched    PolicySwitched, when a WALK / STAND switch finishes
//   pub  /humanoid/robot_heartbeat    Heartbeat (component "robot"), 10 Hz from the main loop
// Commands move the robot only in autonomous mode (parameter i3.enable, then START on the pad in stand-neutral);
// the physical pad always takes over (ArtiH1::olaf_update_mode).
//
// Parameters:
//   robot_config_file          robot yaml (robot_olaf.yaml)
//   model_file                 walking ONNX instead of the robot yaml model_file, "" = the yaml
//   observe                    home, hold the default pose, print the observation
//   no_torque                  home, legs limp, homing offset report
//   imu_calibration            "yaml" | "on" | "off": IMU stabilisation as policy.imu_still_time / forced on / off
//   imu_test_only              IMU test, no motors / pad / safety link
//   use_safety_link            talk to the safety_link node (the launch file sets it with the node)
//   safety_link_config_file    safety_link.yaml, read for the hold times and timeouts
//   start_delay                s between initialize() and the policy (10.0)
//   motor_state_timeout        s: motor states older than this = motor link fault (0.1)
//   joy_timeout                s: pad messages older than this = pad lost (0.2)
//   imu_wait_timeout           s: wait for the first IMU sample at start (5.0)
//   service_timeout            s: hardware node services (2.0)
//   shutdown_on_exit           end the whole process when the control loop ends (true)
//   i3.enable                  autonomous mode available (false)
//   i3.watchdog_timeout        s: commander heartbeat (0.3)
//   i3.pad_threshold           stick deflection that counts as pad input / not neutral (0.3)

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <yaml-cpp/yaml.h>

#include "ros2/i3_arbiter.hpp"
#include "ros2/ros_robot_io.hpp"
#include "arti_h1/ros_safety_io.hpp"
#include "arti_h1/arti_h1.hpp"
// safety_frame/frame.h (included by the two headers above) defines MODE_JOYSTICK and MODE_AUTONOMOUS as macros, and
// RobotStatus has constants with the same names. This file uses only the message constants, so drop the macros
// before the message header is read.
#undef MODE_JOYSTICK
#undef MODE_AUTONOMOUS
#include "humanoid_interfaces/msg/heartbeat.hpp"
#include "humanoid_interfaces/msg/joy_command.hpp"
#include "humanoid_interfaces/msg/policy_switched.hpp"
#include "humanoid_interfaces/msg/robot_status.hpp"

namespace humanoid_controller {

namespace {

// humanoid_interfaces message version this node speaks (humanoid_interfaces version.py)
constexpr uint16_t kI3Major = 1;
constexpr uint16_t kI3Minor = 0;

double wall_seconds() {
    return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

double steady_seconds() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

} // namespace

class ArtiH1ControllerNode : public rclcpp::Node {
public:
    explicit ArtiH1ControllerNode(const rclcpp::NodeOptions& options)
        : rclcpp::Node("arti_h1_controller", options),
          arbiter_(kI3Major, declare_parameter<double>("i3.watchdog_timeout", 0.3),
                   declare_parameter<double>("i3.max_message_age", 0.5)) {
        robot_config_file_ = declare_parameter<std::string>("robot_config_file", "");
        model_file_ = declare_parameter<std::string>("model_file", "");
        observe_ = declare_parameter<bool>("observe", false);
        no_torque_ = declare_parameter<bool>("no_torque", false);
        imu_calibration_ = declare_parameter<std::string>("imu_calibration", "yaml");
        imu_test_only_ = declare_parameter<bool>("imu_test_only", false);
        const bool use_safety_link = declare_parameter<bool>("use_safety_link", false);
        const auto safety_file = declare_parameter<std::string>("safety_link_config_file", "");
        start_delay_ = declare_parameter<double>("start_delay", 10.0);
        const double motor_state_timeout = declare_parameter<double>("motor_state_timeout", 0.1);
        const double joy_timeout = declare_parameter<double>("joy_timeout", 0.2);
        const double imu_wait_timeout = declare_parameter<double>("imu_wait_timeout", 5.0);
        const double service_timeout = declare_parameter<double>("service_timeout", 2.0);
        shutdown_on_exit_ = declare_parameter<bool>("shutdown_on_exit", true);
        i3_enable_ = declare_parameter<bool>("i3.enable", false);
        pad_threshold_ = declare_parameter<double>("i3.pad_threshold", 0.3);

        if (robot_config_file_.empty()) throw std::runtime_error("[arti_h1_controller] robot_config_file is empty.");
        if (no_torque_) observe_ = true;   // same loop as observe, no policy
        if (imu_calibration_ != "yaml" && imu_calibration_ != "on" && imu_calibration_ != "off") {
            throw std::runtime_error("[arti_h1_controller] imu_calibration must be yaml, on or off.");
        }
        const YAML::Node robot_yaml = YAML::LoadFile(robot_config_file_);

        // Hardware IO on this node (subscriptions and clients; the container's executor serves them)
        std::vector<uint8_t> imu_indices;
        for (const auto& s : robot_yaml["sensors"]) imu_indices.push_back(static_cast<uint8_t>(s["index"].as<unsigned>()));
        io_.imus = std::make_unique<RosImuIO>(*this, imu_indices, imu_wait_timeout);
        if (!imu_test_only_) {
            auto motors = std::make_unique<RosMotorIO>(*this, motor_state_timeout, service_timeout);
            motor_io_ = motors.get();
            io_.motors = std::move(motors);
            io_.joy = std::make_unique<RosJoyIO>(*this, joy_timeout);
            if (use_safety_link) {
                if (safety_file.empty()) {
                    throw std::runtime_error("[arti_h1_controller] use_safety_link needs safety_link_config_file.");
                }
                safety_io_ = std::make_unique<RosSafetyIO>(*this, safety::load_safety_link_config(safety_file));
            }
        }

        // I3: subscriptions take best-effort or reliable publishers; publishers are reliable
        const auto sub_qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort();
        const auto pub_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
        command_sub_ = create_subscription<humanoid_interfaces::msg::JoyCommand>(
            "/humanoid/joy_command", sub_qos, [this](humanoid_interfaces::msg::JoyCommand::ConstSharedPtr m) {
                I3Command c;
                c.major = m->major;
                c.seq = m->seq;
                c.request = m->request;
                c.vx = m->vx;
                c.vy = m->vy;
                c.wz = m->wz;
                c.dz = m->dz;
                c.roll = m->roll;
                c.pitch = m->pitch;
                c.yaw = m->yaw;
                c.valid_for = m->valid_for;
                c.age = wall_seconds() - m->stamp;
                std::lock_guard<std::mutex> lock(arbiter_mutex_);
                arbiter_.on_command(steady_seconds(), c);
                warn_stale(c.age);
            });
        heartbeat_sub_ = create_subscription<humanoid_interfaces::msg::Heartbeat>(
            "/humanoid/gateway_heartbeat", sub_qos, [this](humanoid_interfaces::msg::Heartbeat::ConstSharedPtr m) {
                std::lock_guard<std::mutex> lock(arbiter_mutex_);
                const double age = wall_seconds() - m->stamp;
                arbiter_.on_heartbeat(steady_seconds(), m->major, age);
                warn_stale(age);
            });
        status_pub_ = create_publisher<humanoid_interfaces::msg::RobotStatus>("/humanoid/robot_status", pub_qos);
        switched_pub_ = create_publisher<humanoid_interfaces::msg::PolicySwitched>("/humanoid/policy_switched", pub_qos);
        heartbeat_pub_ = create_publisher<humanoid_interfaces::msg::Heartbeat>("/humanoid/robot_heartbeat", pub_qos);

        // Ctrl+C / shutdown: end the control loop (and with it the motor bus, the power request) before the context goes
        shutdown_handle_ = get_node_base_interface()->get_context()->add_pre_shutdown_callback([this] { stop_thread(); });

        running_ = true;
        thread_ = std::thread([this] { run(); });
    }

    ~ArtiH1ControllerNode() override {
        get_node_base_interface()->get_context()->remove_pre_shutdown_callback(shutdown_handle_);
        stop_thread();
    }

private:
    bool keep_running() { return running_.load() && rclcpp::ok(get_node_base_interface()->get_context()); }

    void stop_thread() {
        running_ = false;
        if (thread_.joinable() && std::this_thread::get_id() != thread_.get_id()) thread_.join();
    }

    // Start-up, run and shut-down sequence of the robot, as a thread.
    void run() {
        const auto keep = [this] { return keep_running(); };
        std::unique_ptr<robot::ArtiH1> robot;
        try {
            if (motor_io_ && !motor_io_->wait_for_info(keep)) return;   // homing / gains from the motor bus
            robot = std::make_unique<robot::ArtiH1>(robot_config_file_, model_file_, std::move(io_), std::move(safety_io_));

            if (imu_test_only_) {
                RCLCPP_INFO(get_logger(), "imu_test_only: IMU test only, no motors, pad or safety link");
                robot->start();
                const auto period = std::chrono::microseconds(std::llround(robot->control_dt() * 1e6));
                const int print_every = std::max(1, static_cast<int>(std::lround(0.2 / robot->control_dt())));
                auto next = std::chrono::steady_clock::now();
                for (int tick = 0; keep_running(); ++tick) {
                    robot->imu_test_step();
                    if (tick % print_every == 0) robot->print_imu_test();
                    next += period;
                    std::this_thread::sleep_until(next);
                }
                robot->stop();
                return finish();
            }

            if (imu_calibration_ != "yaml") robot->set_imu_calibration(imu_calibration_ == "on");
            RCLCPP_INFO(get_logger(), "IMU stabilisation: %s",
                        robot->imu_still_time() > 0.0 ? "ON" : "OFF");

            robot->start();
            robot->safety_start();
            if (!robot->wait_for_motor_power(keep)) {
                shutdown(*robot);
                return finish();
            }
            robot->safety_sleep(std::chrono::milliseconds(100));
            robot->initialize();

            if (observe_) {
                observe_loop(*robot);
                shutdown(*robot);
                return finish();
            }

            // start delay in short pieces, so a shutdown does not wait for it
            const auto delay_end = std::chrono::steady_clock::now() + std::chrono::duration<double>(start_delay_);
            while (keep_running() && std::chrono::steady_clock::now() < delay_end) {
                robot->safety_sleep(std::chrono::milliseconds(100));
            }

            if (i3_enable_) robot->enable_autonomous_mode(true, pad_threshold_);
            control_loop(*robot);
        } catch (const std::exception& e) {
            RCLCPP_ERROR(get_logger(), "%s", e.what());
        }
        if (robot) shutdown(*robot);
        finish();
    }

    void shutdown(robot::ArtiH1& robot) {
        robot.shutdown_servo();
        robot.stop();          // motor_bus/stop: the motor bus threads end
        robot.safety_stop();   // power request off: the ESP32 opens the motor contactor
    }

    void finish() {
        RCLCPP_INFO(get_logger(), "control loop ended");
        if (shutdown_on_exit_ && running_.load()) {
            // end the whole process so the launch shows it
            get_node_base_interface()->get_context()->shutdown("arti_h1_controller: control loop ended");
        }
    }

    void observe_loop(robot::ArtiH1& robot) {
        const auto period = std::chrono::microseconds(std::llround(robot.control_dt() * 1e6));
        const int print_every = std::max(1, static_cast<int>(std::lround(0.2 / robot.control_dt())));
        if (no_torque_) robot.set_no_torque();
        auto next = std::chrono::steady_clock::now();
        int tick = 0;
        while (keep_running()) {
            if (!robot.motors_running()) throw std::runtime_error("[arti_h1_controller] Motor communication stopped.");
            robot.observation();
            robot.log_observation();
            robot.update_limp_stats();
            if (no_torque_) {
                if (tick++ % (2 * print_every + print_every / 2) == 0) robot.print_limp_report();
            } else if (tick++ % print_every == 0) {
                robot.print_observation();
            }
            next += period;
            std::this_thread::sleep_until(next);
        }
    }

    void control_loop(robot::ArtiH1& robot) {
        const auto period = std::chrono::microseconds(std::llround(robot.control_dt() * 1e6));
        const int heartbeat_every = std::max(1, static_cast<int>(std::lround(0.1 / robot.control_dt())));   // 10 Hz
        auto next = std::chrono::steady_clock::now();
        robot::ArtiH1::Status status = robot.status();
        for (int tick = 0; keep_running(); ++tick) {
            {
                // I3 target for this tick (the arbiter sees the robot state of the previous tick)
                std::lock_guard<std::mutex> lock(arbiter_mutex_);
                arbiter_.set_robot_state(status.autonomous, status.estop || status.protective_stop);
                const I3Target& t = arbiter_.tick(steady_seconds());
                robot::ArtiH1::ExternalCommand c;
                c.revision = t.revision;
                c.policy = t.policy;
                c.command_seq = t.command_seq;
                c.walk = t.walk;
                c.stand = t.stand;
                robot.set_external_command(c);
            }
            robot.observation();
            robot.control();
            status = robot.status();
            publish_i3(status, tick % heartbeat_every == 0);

            next += period;
            const auto now = std::chrono::steady_clock::now();
            if (next < now) {
                next = now;
            } else {
                std::this_thread::sleep_until(next);
            }
        }
    }

    void publish_i3(const robot::ArtiH1::Status& s, bool heartbeat) {
        try {
            humanoid_interfaces::msg::RobotStatus m;
            m.major = kI3Major;
            m.minor = kI3Minor;
            m.stamp = wall_seconds();
            m.seq = ++status_seq_;
            m.mode = s.autonomous ? humanoid_interfaces::msg::RobotStatus::MODE_AUTONOMOUS
                                  : humanoid_interfaces::msg::RobotStatus::MODE_JOYSTICK;
            m.policy = s.policy;
            m.stop_level = s.estop ? humanoid_interfaces::msg::RobotStatus::STOP_EMERGENCY
                           : s.protective_stop ? humanoid_interfaces::msg::RobotStatus::STOP_PROTECTIVE
                                               : humanoid_interfaces::msg::RobotStatus::STOP_NONE;
            m.switching = s.switching;
            m.fallen = s.fallen;   // with a safety link a fall is a latched emergency stop (without one the loop ends)
            m.pose_settled = s.pose_settled;
            {
                std::lock_guard<std::mutex> lock(arbiter_mutex_);
                m.watchdog_tripped = arbiter_.watchdog_tripped();
                m.last_command_seq = arbiter_.last_command_seq();
            }
            m.cmd_vx = s.cmd[0];
            m.cmd_vy = s.cmd[1];
            m.cmd_wz = s.cmd[2];
            m.meas_vx = s.meas[0];
            m.meas_vy = s.meas[1];
            m.meas_wz = s.meas[2];
            m.battery_soc = -1.0;   // unknown (the safety board reports the motor voltage only)
            status_pub_->publish(m);

            if (s.policy_switches != policy_switches_) {
                policy_switches_ = s.policy_switches;
                humanoid_interfaces::msg::PolicySwitched p;
                p.major = kI3Major;
                p.minor = kI3Minor;
                p.stamp = m.stamp;
                p.policy = s.policy;
                p.command_seq = s.switch_command_seq;
                switched_pub_->publish(p);
            }
            if (heartbeat) {
                humanoid_interfaces::msg::Heartbeat h;
                h.major = kI3Major;
                h.minor = kI3Minor;
                h.stamp = m.stamp;
                h.component = "robot";
                h.counter = ++heartbeat_counter_;
                heartbeat_pub_->publish(h);
            }
        } catch (const std::exception& e) {
            // never let I3 publishing stop the control loop (e.g. during shutdown)
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "I3 publish failed: %s", e.what());
        }
    }

    // parameters
    std::string robot_config_file_;
    std::string model_file_;
    bool observe_{false};
    bool no_torque_{false};
    std::string imu_calibration_;
    bool imu_test_only_{false};
    double start_delay_{10.0};
    bool shutdown_on_exit_{true};
    bool i3_enable_{false};
    double pad_threshold_{0.3};

    // hardware IO, handed to the robot class in the control thread
    robot_io::RobotIO io_;
    RosMotorIO* motor_io_{nullptr};
    std::unique_ptr<RosSafetyIO> safety_io_;

    // I3
    // arbiter_mutex_ held. Says once per 5 s that I3 messages are dropped for their age (network delay, or the
    // sender's clock and this computer's clock apart).
    void warn_stale(double age) {
        if (arbiter_.stale() == stale_seen_) return;
        stale_seen_ = arbiter_.stale();
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                             "I3 message dropped: age %.3f s is outside i3.max_message_age (%u dropped). "
                             "Check the network delay and the clocks of both computers.", age, stale_seen_);
    }

    uint32_t stale_seen_{0};
    std::mutex arbiter_mutex_;
    I3Arbiter arbiter_;
    rclcpp::Subscription<humanoid_interfaces::msg::JoyCommand>::SharedPtr command_sub_;
    rclcpp::Subscription<humanoid_interfaces::msg::Heartbeat>::SharedPtr heartbeat_sub_;
    rclcpp::Publisher<humanoid_interfaces::msg::RobotStatus>::SharedPtr status_pub_;
    rclcpp::Publisher<humanoid_interfaces::msg::PolicySwitched>::SharedPtr switched_pub_;
    rclcpp::Publisher<humanoid_interfaces::msg::Heartbeat>::SharedPtr heartbeat_pub_;
    uint32_t status_seq_{0};
    uint32_t heartbeat_counter_{0};
    uint32_t policy_switches_{0};

    // control thread
    rclcpp::PreShutdownCallbackHandle shutdown_handle_;
    std::atomic<bool> running_{false};
    std::thread thread_;
};

} // namespace humanoid_controller

RCLCPP_COMPONENTS_REGISTER_NODE(humanoid_controller::ArtiH1ControllerNode)
