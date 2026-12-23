// ArtiH1: construction (robot yaml, policies, safety link) and destruction

#include <algorithm>
#include <array>
#include <cmath>
#include <ctime>
#include <string>
#include <thread>
#include <chrono>
#include <iostream>
#include <stdexcept>

#include <yaml-cpp/yaml.h>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "policy/onnx_policy.hpp"

#include "arti_h1/arti_h1.hpp"
#include "arti_h1/arti_h1_common.hpp"

using namespace robot::arti_h1_detail;

robot::ArtiH1::ArtiH1(const std::string& config_file, const std::string& model_file, robot_io::RobotIO io,
                      std::unique_ptr<safety::SafetyIO> safety_io)
    : robot::Robot(config_file, std::move(io)) {
    const bool sensors_only = this->sensors_only();
    const bool model_override = !model_file.empty() && model_file != model_file_;
    if (!model_file.empty()) model_file_ = model_file;
    std::cout << "[ArtiH1] policy model: " << model_file_ << std::endl;
    if (motors_.size() != NUM_JOINTS) {
        throw std::runtime_error("[ArtiH1::ArtiH1] Invalid number of joints.");
    }

    for (const auto& motor : motors_) {
        const auto joint_id = kinematics_->joint_id(motor.name);
        
        joint_ids_.push_back(joint_id);
        joint_id_to_motor_index_[joint_id] = motor.index;
    }

    for (const auto& sensor : sensors_) {
        if (sensor.name == "imu_body") {
            imu_sensor_index_ = sensor.index;
            imu_frame_id_ = kinematics_->frame_id(sensor.frame);
            imu_translation_ = Eigen::Vector3d(sensor.translation.data());
            frame_q_imu_ = Eigen::Quaterniond(sensor.orientation.data()).normalized();
        }
    }

    for (const auto& foot : foots_) {
        foot_frame_ids_.push_back(kinematics_->frame_id(foot.name));
        foot_toe_offsets_.push_back(Eigen::Vector3d(foot.offset.data()));
    }

    auto walk_policy = std::make_unique<controller::OnnxPolicy>(model_file_);
    walk_policy_ = walk_policy.get();
    controller_ = std::move(walk_policy);
    controller_->initialize();

    const YAML::Node policy = YAML::LoadFile(config_file)["policy"];
    if (!policy) throw std::runtime_error("[ArtiH1::ArtiH1] robot yaml has no 'policy' section.");
    default_pose_ = read_array<NUM_JOINTS>(policy, "default_pose");
    // joint readings on the jig (no_torque report); zeros when the jig holds the joint zero pose
    if (policy["jig_pose"]) jig_pose_ = read_array<NUM_JOINTS>(policy, "jig_pose");
    // the Olaf walk / stand policies are the only ones this controller runs
    if (!policy["observation"] || policy["observation"].as<std::string>() != "olaf") {
        throw std::runtime_error("[ArtiH1::ArtiH1] robot yaml policy.observation must be 'olaf'.");
    }
    olaf_obs_ = true;
    observation_size_ = OLAF_WALK_OBSERVATION_SIZE;   // log width; standing pads one column
    std::cout << "[ArtiH1] observation: olaf (walk 80 / stand 79)" << std::endl;
    if (olaf_obs_) {
        const YAML::Node olaf = YAML::LoadFile(config_file)["olaf"];
        if (!olaf) throw std::runtime_error("[ArtiH1::ArtiH1] policy.observation olaf needs an 'olaf' section.");
        olaf_stand_controller_ = std::make_unique<controller::OnnxPolicy>(olaf["stand_model_file"].as<std::string>());
        olaf_stand_controller_->initialize();
        olaf_walk_period_ = olaf["walk_period"].as<double>();
        olaf_walk_start_phase_ = olaf["walk_start_phase"].as<double>();
        olaf_path_max_distance_ = olaf["path_max_distance"].as<double>();
        olaf_path_max_yaw_ = olaf["path_max_yaw"].as<double>();
        olaf_stand_path_tau_ = olaf["stand_path_tau"].as<double>();
        const auto clip = olaf["thermal_clip"].as<std::vector<double>>();
        olaf_thermal_clip_ = {clip.at(0), clip.at(1)};
        const auto walk_range = olaf["walk_command_range"].as<std::vector<std::vector<double>>>();
        const auto stand_range = olaf["stand_command_range"].as<std::vector<std::vector<double>>>();
        if (walk_range.size() != 3 || stand_range.size() != 4) {
            throw std::runtime_error("[ArtiH1::ArtiH1] olaf.walk_command_range needs 3, stand_command_range 4 [min, max] pairs.");
        }
        for (std::size_t i = 0; i < 3; ++i) olaf_walk_range_[i] = {walk_range[i].at(0), walk_range[i].at(1)};
        for (std::size_t i = 0; i < 4; ++i) olaf_stand_range_[i] = {stand_range[i].at(0), stand_range[i].at(1)};
        olaf_stand_rate_ = read_array<4>(olaf, "stand_command_rate");
        if (olaf["stand_stick_expo"]) olaf_stand_stick_expo_ = std::clamp(olaf["stand_stick_expo"].as<double>(), 0.0, 1.0);
        if (olaf["stand_target_tau"]) olaf_stand_target_tau_ = std::max(0.0, olaf["stand_target_tau"].as<double>());
        olaf_knn_ = olaf["reference_knn"].as<int>();
        if (olaf["contact_tolerance"]) olaf_contact_tolerance_ = olaf["contact_tolerance"].as<double>();
        // contact-aided InEKF noise (training ArtiH1OlafEnvCfg.ekf_*)
        OlafInEKF::Params ep;
        if (const YAML::Node e = olaf["ekf"]) {
            const auto get = [&e](const char* key, double& v) { if (e[key]) v = e[key].as<double>(); };
            get("gyro_noise", ep.gyro_noise);
            get("accel_noise", ep.accel_noise);
            get("gyro_bias_noise", ep.gyro_bias_noise);
            get("accel_bias_noise", ep.accel_bias_noise);
            get("contact_noise", ep.contact_noise);
            get("fk_noise", ep.fk_noise);
            get("init_rot", ep.init_rot);
            get("init_vel", ep.init_vel);
            get("init_pos", ep.init_pos);
            get("init_gyro_bias", ep.init_gyro_bias);
            get("init_accel_bias", ep.init_accel_bias);
            if (e["freeze_gyro_bias_z"]) ep.freeze_gyro_bias_z = e["freeze_gyro_bias_z"].as<bool>();
        }
        olaf_ekf_.configure(ep);
        // runtime chain (training action_first_order_hold / action_lowpass_hz / action_rate_limit, sim 600 Hz)
        if (olaf["actuator_rate"]) olaf_actuator_rate_ = olaf["actuator_rate"].as<double>();
        if (olaf["action_lowpass_hz"]) olaf_lowpass_hz_ = olaf["action_lowpass_hz"].as<double>();
        olaf_stand_lowpass_hz_ = olaf["stand_action_lowpass_hz"] ? olaf["stand_action_lowpass_hz"].as<double>()
                                                                 : olaf_lowpass_hz_;
        if (olaf["stand_switch_timeout"]) olaf_stand_switch_timeout_ = olaf["stand_switch_timeout"].as<double>();
        if (olaf["action_scale"]) olaf_action_scale_ = read_array<NUM_JOINTS>(olaf, "action_scale");
        if (olaf["action_rate_limit"]) olaf_rate_limit_ = olaf["action_rate_limit"].as<double>();
        const auto keys = YAML::LoadFile(olaf["walk_keys_file"].as<std::string>())["walk_keys"]
                              .as<std::vector<std::vector<double>>>();
        for (const auto& k : keys) olaf_walk_keys_.push_back({k.at(0), k.at(1), k.at(2)});
        if (olaf_walk_keys_.empty()) throw std::runtime_error("[ArtiH1::ArtiH1] olaf.walk_keys_file has no walk_keys.");
        std::cout << "[ArtiH1] olaf: walk model " << model_file_ << ", stand model "
                  << olaf["stand_model_file"].as<std::string>() << ", " << olaf_walk_keys_.size()
                  << " walk reference keys. Pad: cross = walk, circle = stand at the next touchdown (starts standing)." << std::endl;
        std::cout << "[ArtiH1] olaf runtime: first-order hold to " << olaf_actuator_rate_ << " Hz, slew "
                  << olaf_rate_limit_ << " rad/s, low-pass walk " << olaf_lowpass_hz_ << " Hz / stand "
                  << olaf_stand_lowpass_hz_ << " Hz (servo thread)" << std::endl;
    }
    // Walking PD gains: motor.yaml 'kp' / 'kd' per motor (driver units, the real robot gains).
    for (std::size_t i = 0; i < NUM_JOINTS && motor_io_; ++i) {
        policy_kp_[i] = motor_io_->gains(static_cast<uint8_t>(i)).kp;
        policy_kd_[i] = motor_io_->gains(static_cast<uint8_t>(i)).kd;
    }
    control_dt_ = policy["control_dt"].as<double>();
    if (policy["initial_gait_phase"]) initial_gait_phase_ = policy["initial_gait_phase"].as<double>();
    if (policy["max_tilt"]) max_tilt_ = policy["max_tilt"].as<double>();
    if (policy["imu_still_time"]) imu_still_time_ = policy["imu_still_time"].as<double>();
    if (policy["imu_converge_tolerance"]) imu_converge_tolerance_ = policy["imu_converge_tolerance"].as<double>();
    if (policy["imu_converge_timeout"]) imu_converge_timeout_ = policy["imu_converge_timeout"].as<double>();
    if (policy["imu_attitude_gain"]) imu_attitude_gain_ = policy["imu_attitude_gain"].as<double>();
    if (policy["imu_stale_time"]) imu_stale_time_ = policy["imu_stale_time"].as<double>();
    if (policy["fault_settle_time"]) fault_settle_time_ = policy["fault_settle_time"].as<double>();
    if (policy["imu_recover_time"]) imu_recover_time_ = policy["imu_recover_time"].as<double>();
    if (policy["stick_deadzone"]) stick_deadzone_ = policy["stick_deadzone"].as<double>();

    // ESP32 safety link from the caller (the safety_link node); none = no safety link. Not used in the IMU test:
    // nothing that can power the motors is opened there.
    if (!sensors_only && safety_io) {
        safety_link_ = std::move(safety_io);
        const auto& cfg = safety_link_->config();
        safety_rearm_combo_.set_hold_ms(cfg.rearm_hold_ms);
        safety_tof_cal_combo_.set_hold_ms(cfg.tof_cal_hold_ms);
        std::cout << "[ArtiH1] ESP32 safety link: " << cfg.device << " (safety_link node)" << std::endl;
    } else if (!sensors_only) {
        std::cout << "[ArtiH1] no ESP32 safety link (no safety_link node configured)." << std::endl;
    }

    open_logs(config_file, sensors_only, model_override);

    observation_.clear();
    action_.clear();

    for (std::size_t i = 0; i < 8; ++i) {
        motor_command_[i].kp = 0.0;
        motor_command_[i].kd = 0.0;
    }
    for (std::size_t i = 8; i < 12; ++i) {
        motor_command_[i].kp = 0.0;
        motor_command_[i].kd = 0.0;
    }
}

robot::ArtiH1::~ArtiH1() {
    olaf_servo_stop();
    safety_stop();
    if (log_file_ != nullptr) {
        std::fclose(log_file_);
        log_file_ = nullptr;
    }
    if (imu_test_log_ != nullptr) {
        std::fclose(imu_test_log_);
        imu_test_log_ = nullptr;
    }
}
