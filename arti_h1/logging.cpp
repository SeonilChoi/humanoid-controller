// ArtiH1: CSV logs (runtime log, IMU test log) and the observe / IMU test printouts

#include <algorithm>
#include <array>
#include <cmath>
#include <ctime>
#include <string>
#include <thread>
#include <chrono>
#include <iostream>
#include <stdexcept>

#include <cstdio>

#include <yaml-cpp/yaml.h>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "hardware/imu/sensor_interface.hpp"
#include "hardware/imu/imu.hpp"

#include "arti_h1/arti_h1.hpp"
#include "arti_h1/arti_h1_common.hpp"

using namespace robot::arti_h1_detail;

void robot::ArtiH1::open_logs(const std::string& config_file, bool sensors_only, bool model_override) {
    const YAML::Node log_file = YAML::LoadFile(config_file)["log_file"];
    if (sensors_only && log_file && !log_file.as<std::string>().empty()) {
        // IMU test: <log_file>_imu_YYYYmmdd_HHMMSS.csv, one column group per IMU in the robot yaml 'sensors'
        char stamp[32];
        const std::time_t now = std::time(nullptr);
        std::strftime(stamp, sizeof(stamp), "_imu_%Y%m%d_%H%M%S.csv", std::localtime(&now));
        const std::string path = log_file.as<std::string>() + stamp;
        imu_test_log_ = std::fopen(path.c_str(), "w");
        if (imu_test_log_ == nullptr) {
            std::cerr << "[ArtiH1] Cannot open log file " << path << ", logging disabled." << std::endl;
        } else {
            std::fprintf(imu_test_log_, "t");
            for (const auto& sensor : sensors_) {
                const char* n = sensor.name.c_str();
                std::fprintf(imu_test_log_, ",%s_qw,%s_qx,%s_qy,%s_qz,%s_gx,%s_gy,%s_gz,%s_ax,%s_ay,%s_az,%s_temp",
                             n, n, n, n, n, n, n, n, n, n, n);
            }
            std::fprintf(imu_test_log_, "\n");
            std::cout << "[ArtiH1] IMU test log: " << path << std::endl;
        }
    } else if (log_file && !log_file.as<std::string>().empty()) {
        // <log_file>_YYYYmmdd_HHMMSS.csv, so runs never overwrite each other; a model picked with the model_file
        // parameter adds its file name: <log_file>_<model>_YYYYmmdd_HHMMSS.csv
        std::string prefix = log_file.as<std::string>();
        if (model_override) {
            std::string stem = model_file_.substr(model_file_.find_last_of('/') + 1);
            if (stem.size() > 5 && stem.compare(stem.size() - 5, 5, ".onnx") == 0) stem.resize(stem.size() - 5);
            prefix += "_" + stem;
        }
        char stamp[32];
        const std::time_t now = std::time(nullptr);
        std::strftime(stamp, sizeof(stamp), "_%Y%m%d_%H%M%S.csv", std::localtime(&now));
        const std::string path = prefix + stamp;
        log_file_ = std::fopen(path.c_str(), "w");
        if (log_file_ == nullptr) {
            std::cerr << "[ArtiH1] Cannot open log file " << path << ", logging disabled." << std::endl;
        } else {
            std::fprintf(log_file_, "t,phase");
            for (std::size_t i = 0; i < observation_size_; ++i) std::fprintf(log_file_, ",obs_%zu", i);
            for (const char* name : kPolicyJointNames) std::fprintf(log_file_, ",q_des_%s", name);
            for (const char* name : kPolicyJointNames) std::fprintf(log_file_, ",action_%s", name);
            for (const char* name : kPolicyJointNames) {
                std::fprintf(log_file_, ",pos_%s,vel_%s,tau_%s,temp_%s", name, name, name, name);
            }
            std::fprintf(log_file_, ",imu_qw,imu_qx,imu_qy,imu_qz,imu_gx,imu_gy,imu_gz,imu_ax,imu_ay,imu_az,imu_temp,att_qw,att_qx,att_qy,att_qz");
            // motor error code (Unitree: 1 overheat, 2 overcurrent, 3 overvoltage, 4 encoder fault)
            for (const char* name : kPolicyJointNames) std::fprintf(log_file_, ",err_%s", name);
            // fault bits: 1 IMU stopped, 2 motor link, 4 joystick lost, 8 IMU hold (policy stopped, pose held),
            // 16 emergency stop, 32 ToF protective stop cause present
            std::fprintf(log_file_, ",fault");
            // olaf: mode (1 walk, 0 stand), estimated pelvis position / velocity (estimator world frame), path frame,
            // estimated foot contacts, control input g (walk: vx vy wz, stand: dz roll pitch yaw)
            if (olaf_obs_) {
                std::fprintf(log_file_, ",olaf_walk,est_x,est_y,est_z,est_vx,est_vy,est_vz,path_x,path_y,path_psi,"
                                        "contact_l,contact_r,g0,g1,g2,g3");
            }
            // ESP32 safety link (only with a link): link healthy, last ESP_STATUS fields, its age
            if (safety_link_) {
                std::fprintf(log_file_, ",safety_link_ok,safety_state,safety_trip,safety_faults,safety_stop_flags,"
                                        "safety_coil,safety_motor_mv,safety_tof_min_mm,safety_tof_age_ms,safety_status_age_ms");
            }
            std::fprintf(log_file_, "\n");
            std::cout << "[ArtiH1] Logging every control step to " << path << std::endl;
        }
    }
}

void robot::ArtiH1::imu_test_step() {
    const auto now = std::chrono::steady_clock::now();
    if (imu_test_data_.empty()) imu_test_start_ = now;
    imu_test_data_.resize(sensors_.size());

    for (std::size_t i = 0; i < sensors_.size(); ++i) {
        imu_test_data_[i] = sensor_interface::imu_data_t{};
        if (imu_io_->has_imu(sensors_[i].index)) {
            imu_io_->read(sensors_[i].index, imu_test_data_[i]);
        }
    }

    if (imu_test_log_ == nullptr) return;
    std::fprintf(imu_test_log_, "%.4f", std::chrono::duration<double>(now - imu_test_start_).count());
    for (const auto& d : imu_test_data_) {
        for (const double v : d.orientation) std::fprintf(imu_test_log_, ",%.8g", v);
        for (const double v : d.angular_velocity) std::fprintf(imu_test_log_, ",%.7g", v);
        for (const double v : d.linear_acceleration) std::fprintf(imu_test_log_, ",%.7g", v);
        std::fprintf(imu_test_log_, ",%.2f", d.temperature);
    }
    std::fprintf(imu_test_log_, "\n");
}

void robot::ArtiH1::print_imu_test() const {
    constexpr double DEG = 180.0 / PI;
    constexpr double kMovingRate = 30.0;   // deg/s: turning a sensor by hand is far above this, still noise far below

    std::printf("\n[imu-test] %-12s idx  roll    pitch   yaw (deg) | gyro (deg/s)          |gyro| | |acc| m/s^2  temp\n", "name");
    for (std::size_t i = 0; i < imu_test_data_.size(); ++i) {
        const auto& d = imu_test_data_[i];
        const Eigen::Quaterniond q(d.orientation[0], d.orientation[1], d.orientation[2], d.orientation[3]);
        double roll = 0.0, pitch = 0.0, yaw = 0.0;
        if (q.norm() > 0.5) {
            const Eigen::Matrix3d r = q.normalized().toRotationMatrix();
            roll = std::atan2(r(2, 1), r(2, 2)) * DEG;
            pitch = -std::asin(std::clamp(r(2, 0), -1.0, 1.0)) * DEG;
            yaw = std::atan2(r(1, 0), r(0, 0)) * DEG;
        }
        const Eigen::Vector3d w(d.angular_velocity[0] * DEG, d.angular_velocity[1] * DEG, d.angular_velocity[2] * DEG);
        const Eigen::Vector3d a(d.linear_acceleration[0], d.linear_acceleration[1], d.linear_acceleration[2]);
        std::printf("[imu-test] %-12s %3u  %+7.2f %+7.2f %+7.2f | %+7.1f %+7.1f %+7.1f %6.1f | %6.3f      %5.1f%s\n",
                    sensors_[i].name.c_str(), sensors_[i].index, roll, pitch, yaw, w.x(), w.y(), w.z(), w.norm(),
                    a.norm(), d.temperature, w.norm() > kMovingRate ? "  <== MOVING" : "");
    }
    std::fflush(stdout);
}

void robot::ArtiH1::print_observation() const {
    const auto& o = observation_;
    constexpr double DEG = 180.0 / PI;
    if (olaf_obs_) {
        if (o.size() < OLAF_STAND_OBSERVATION_SIZE) return;
        std::printf("\n[observe] olaf %s | pelvis in path frame x %+.3f y %+.3f height %+.4f m | path R row-major "
                    "(%+.2f %+.2f / %+.2f %+.2f / %+.2f %+.2f)\n", olaf_walking_ ? "WALK" : "STAND", o[0], o[1], o[2],
                    o[3], o[4], o[5], o[6], o[7], o[8]);
        std::printf("[observe] pelvis vel (pelvis frame) %+.3f %+.3f %+.3f m/s | gyro %+.3f %+.3f %+.3f rad/s | "
                    "contact L %d R %d | est pos %+.3f %+.3f %+.3f | path %+.3f %+.3f %+.1f deg\n", o[9], o[10], o[11],
                    o[12], o[13], o[14], olaf_contact_[0] ? 1 : 0, olaf_contact_[1] ? 1 : 0, olaf_pos_.x(), olaf_pos_.y(),
                    olaf_pos_.z(), olaf_path_[0], olaf_path_[1], olaf_path_[2] * DEG);
        std::printf("[observe] joint               pos-default(deg)  vel(rad/s)  temp obs\n");
        for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
            std::printf("[observe]   %-18s %+8.2f          %+7.3f     %+.2f\n", kPolicyJointNames[i], o[15 + i] * DEG,
                        o[27 + i], o[63 + i]);
        }
        std::printf("[observe] g (%+.3f %+.3f %+.3f %+.3f)\n", olaf_g_[0], olaf_g_[1], olaf_g_[2], olaf_g_[3]);
        std::fflush(stdout);
        return;
    }
}

void robot::ArtiH1::log_observation() {
    if (log_file_ != nullptr) write_log_row();
}

void robot::ArtiH1::write_log_row() {
    // row = state the policy saw (observation_, motor / IMU read in observation()) and what it answered
    if (log_start_ == std::chrono::steady_clock::time_point{}) log_start_ = std::chrono::steady_clock::now();
    const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - log_start_).count();
    std::fprintf(log_file_, "%.4f,%.5f", t, gait_phase_);
    for (const double v : observation_) std::fprintf(log_file_, ",%.7g", v);   // full precision: replayed through ONNX
    for (std::size_t i = observation_.size(); i < observation_size_; ++i) std::fprintf(log_file_, ",nan");
    // observe mode has no policy output: q_des / action columns are nan there
    const bool policy_ran = action_.size() == NUM_JOINTS;
    for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
        if (policy_ran) std::fprintf(log_file_, ",%.7g", action_[i]); else std::fprintf(log_file_, ",nan");
    }
    for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
        if (policy_ran) std::fprintf(log_file_, ",%.7g", previous_actions_[i]); else std::fprintf(log_file_, ",nan");
    }
    for (const char* name : kPolicyJointNames) {
        const auto& s = last_motor_status_[joint_id_to_motor_index_.at(kinematics_->joint_id(name))];
        std::fprintf(log_file_, ",%.7g,%.7g,%.5g,%.0f", s.position, s.velocity, s.torque, s.temperature);
    }
    for (const double v : last_imu_orientation_) std::fprintf(log_file_, ",%.8g", v);
    for (const double v : last_imu_angular_velocity_) std::fprintf(log_file_, ",%.7g", v);
    for (const double v : last_imu_linear_acceleration_) std::fprintf(log_file_, ",%.7g", v);
    std::fprintf(log_file_, ",%.2f", last_imu_temperature_);
    for (const double v : last_attitude_) std::fprintf(log_file_, ",%.8g", v);
    for (const char* name : kPolicyJointNames) {
        std::fprintf(log_file_, ",%d", last_motor_status_[joint_id_to_motor_index_.at(kinematics_->joint_id(name))].error);
    }
    std::fprintf(log_file_, ",%d", fault_);
    if (olaf_obs_) {
        std::fprintf(log_file_, ",%d,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%d,%d,%.6g,%.6g,%.6g,%.6g",
                     olaf_walking_ ? 1 : 0, olaf_pos_.x(), olaf_pos_.y(), olaf_pos_.z(), olaf_vel_.x(), olaf_vel_.y(),
                     olaf_vel_.z(), olaf_path_[0], olaf_path_[1], olaf_path_[2], olaf_contact_[0] ? 1 : 0,
                     olaf_contact_[1] ? 1 : 0, olaf_g_[0], olaf_g_[1], olaf_g_[2], olaf_g_[3]);
    }
    if (safety_link_) {
        const auto& s = safety_view_.status;
        const long long age = safety_view_.have_status ? static_cast<long long>(safety_view_.status_age_ms) : -1;
        std::fprintf(log_file_, ",%d,%u,%u,%u,%u,%u,%u,%u,%u,%lld", safety_healthy_ ? 1 : 0, unsigned(s.state),
                     unsigned(s.trip_reason), unsigned(s.faults), unsigned(s.stop_flags), unsigned(s.coil),
                     unsigned(s.motor_mv), unsigned(s.tof_min_mm), unsigned(s.tof_age_ms), age);
    }
    std::fprintf(log_file_, "\n");
}
