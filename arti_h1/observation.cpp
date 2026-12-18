// ArtiH1: observation: IMU attitude, contact-aided InEKF state estimate, path frame and the policy observation

#include <algorithm>
#include <array>
#include <cmath>
#include <ctime>
#include <string>
#include <thread>
#include <chrono>
#include <iostream>
#include <stdexcept>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "hardware/motor/motor_interface.hpp"
#include "hardware/imu/sensor_interface.hpp"
#include "hardware/imu/imu.hpp"

#include "arti_h1/arti_h1.hpp"
#include "arti_h1/arti_h1_common.hpp"

using namespace robot::arti_h1_detail;

// 10-28 16:05 walking log: in every still window after walking the MTi-3 roll / pitch was 1.5-3.4 deg away from the
// accelerometer tilt (robot standing still, so the accelerometer is the truth). Own attitude instead: integrate the
// bias-corrected gyro and pull roll / pitch toward the accelerometer with imu_attitude_gain (1/s), trusting the
// accelerometer less when |a| is far from g (impacts). Offline on that log (gain 0.5-1): still-window error <= 0.4 deg.
// Starts from the MTi orientation (checked against the accelerometer in initialize()); yaw only follows the gyro,
// which is fine because the policy only sees the heading frame.
Eigen::Quaterniond robot::ArtiH1::update_attitude(const sensor_interface::imu_data_t& imu_data,
                                                  const Eigen::Quaterniond& mti_q) {
    const auto now = std::chrono::steady_clock::now();
    if (!attitude_initialized_) {
        attitude_q_ = mti_q;
        attitude_time_ = now;
        attitude_initialized_ = true;
        return attitude_q_;
    }
    const double dt = std::clamp(std::chrono::duration<double>(now - attitude_time_).count(), 0.0, 0.1);
    attitude_time_ = now;

    Eigen::Vector3d omega(imu_data.angular_velocity[0] - imu_gyro_bias_[0],
                          imu_data.angular_velocity[1] - imu_gyro_bias_[1],
                          imu_data.angular_velocity[2] - imu_gyro_bias_[2]);
    const Eigen::Vector3d accel(imu_data.linear_acceleration[0], imu_data.linear_acceleration[1],
                                imu_data.linear_acceleration[2]);
    const double accel_norm = accel.norm();
    if (accel_norm > 1.0) {
        // up direction in the sensor frame: estimated (from the attitude) vs measured (accelerometer)
        const Eigen::Vector3d up = attitude_q_.toRotationMatrix().transpose() * Eigen::Vector3d::UnitZ();
        const double trust = std::exp(-std::pow((accel_norm - 9.81) / 0.5, 2));
        omega += imu_attitude_gain_ * trust * (accel / accel_norm).cross(up);
    }
    const Eigen::Quaterniond omega_q(0.0, omega.x(), omega.y(), omega.z());
    attitude_q_.coeffs() += 0.5 * dt * (attitude_q_ * omega_q).coeffs();
    attitude_q_.normalize();
    return attitude_q_;
}

void robot::ArtiH1::observation() {
    // once per main-loop tick (control loop and observe): safety heartbeat, ESP_STATUS reactions, pad combos
    safety_service();

    observation_.clear();
    observation_.reserve(observation_size_);

    motor_interface::motor_state_t motor_status[NUM_JOINTS]{};
    motor_io_->read(motor_status);
    std::copy(motor_status, motor_status + NUM_JOINTS, last_motor_status_);

    // update kinematics with current motor positions
    Eigen::VectorXd joint_positions = Eigen::VectorXd::Zero(NUM_JOINTS);

    for (const auto& joint_id : joint_ids_) {
        const int joint_index = kinematics_->joint_index(joint_id);
        joint_positions[joint_index] = motor_status[joint_id_to_motor_index_.at(joint_id)].position;
    }

    kinematics_->update(joint_positions);

    // read IMU data
    sensor_interface::imu_data_t imu_data{};
    imu_io_->read(imu_sensor_index_, imu_data);
    for (std::size_t i = 0; i < 4; ++i) last_imu_orientation_[i] = imu_data.orientation[i];
    for (std::size_t i = 0; i < 3; ++i) last_imu_angular_velocity_[i] = imu_data.angular_velocity[i];
    for (std::size_t i = 0; i < 3; ++i) last_imu_linear_acceleration_[i] = imu_data.linear_acceleration[i];
    last_imu_temperature_ = imu_data.temperature;

    // 10-29 09:44 walking log: every IMU field froze at 71.5 s (no more MTi packets) and the policy walked on the
    // stale attitude for 90 s. Real samples never repeat exactly at 60 Hz, so a sample that stops changing = IMU lost.
    const std::array<double, 6> imu_sample{imu_data.angular_velocity[0], imu_data.angular_velocity[1],
                                           imu_data.angular_velocity[2], imu_data.linear_acceleration[0],
                                           imu_data.linear_acceleration[1], imu_data.linear_acceleration[2]};
    const auto now = std::chrono::steady_clock::now();
    if (imu_sample != imu_last_sample_) {
        imu_last_sample_ = imu_sample;
        imu_sample_time_ = now;
        imu_stale_ = false;
    } else if (imu_stale_time_ > 0.0 &&
               std::chrono::duration<double>(now - imu_sample_time_).count() > imu_stale_time_) {
        imu_stale_ = true;
    }

    Eigen::Quaterniond world_q_imu(
        imu_data.orientation[0],
        imu_data.orientation[1],
        imu_data.orientation[2],
        imu_data.orientation[3]
    );
    if (world_q_imu.norm() < 1.0e-8) {
        throw std::runtime_error("[ArtiH1::observation] Invalid IMU orientation.");
    }
    world_q_imu.normalize();
    if (imu_attitude_gain_ > 0.0) world_q_imu = update_attitude(imu_data, world_q_imu);
    last_attitude_ = {world_q_imu.w(), world_q_imu.x(), world_q_imu.y(), world_q_imu.z()};

    const Eigen::Matrix3d world_R_imu = world_q_imu.toRotationMatrix();

    const Eigen::Matrix3d root_R_frame = kinematics_->frame_rotation(imu_frame_id_);

    const Eigen::Matrix3d frame_R_imu = frame_q_imu_.toRotationMatrix();

    const Eigen::Matrix3d root_R_imu = root_R_frame * frame_R_imu;

    const Eigen::Matrix3d world_R_root = world_R_imu * root_R_imu.transpose();

    const double heading = std::atan2(world_R_root(1, 0), world_R_root(0, 0));

    const Eigen::Matrix3d heading_R_world = Eigen::AngleAxisd(
        -heading,
        Eigen::Vector3d::UnitZ()
    ).toRotationMatrix();

    const Eigen::Matrix3d true_heading_R_root = heading_R_world * world_R_root;
    true_tilt_cos_ = true_heading_R_root(2, 2);

    const Eigen::Vector3d angular_velocity_imu(
        imu_data.angular_velocity[0] - imu_gyro_bias_[0],
        imu_data.angular_velocity[1] - imu_gyro_bias_[1],
        imu_data.angular_velocity[2] - imu_gyro_bias_[2]
    );

    if (olaf_obs_) {
        // InEKF inputs in the pelvis axes at the IMU (the sim IMU: pelvis orientation, ARTI_H1_IMU_OFFSET_FROM_PELVIS):
        // gyro (bias calibrated), accelerometer (specific force), IMU position in the pelvis frame
        const Eigen::Vector3d accel_imu(imu_data.linear_acceleration[0], imu_data.linear_acceleration[1],
                                        imu_data.linear_acceleration[2]);
        const Eigen::Vector3d imu_root = kinematics_->frame_position(imu_frame_id_) + root_R_frame * imu_translation_;
        olaf_estimate(world_R_root, root_R_imu * angular_velocity_imu, root_R_imu * accel_imu, imu_root);
        olaf_update_command(motor_status);
        olaf::ObservationInput in;
        in.path = olaf_path_;
        in.pos = olaf_pos_;
        in.R = olaf_R_;
        in.vel = olaf_vel_;
        in.gyro = root_R_imu * angular_velocity_imu;
        for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
            const auto& m = motor_status[joint_id_to_motor_index_.at(kinematics_->joint_id(kPolicyJointNames[i]))];
            in.joint_pos[i] = m.position;
            in.joint_vel[i] = m.velocity;
            in.temperature[i] = m.temperature;
        }
        in.default_pose = default_pose_;
        in.action = previous_actions_;
        in.action_prev = previous_actions2_;
        in.thermal_clip = olaf_thermal_clip_;
        in.walking = olaf_walking_;
        in.phase = olaf_phase_;
        in.g = olaf_g_;
        olaf::build_observation(in, observation_);   // layout in arti_h1/olaf_math.hpp
        {
            const Eigen::Vector3d v = olaf_R_.transpose() * olaf_vel_;
            const Eigen::Vector3d w = root_R_imu * angular_velocity_imu;
            olaf_meas_ = {v.x(), v.y(), w.z()};                         // status only (I3 RobotStatus)
        }
        gait_phase_ = olaf_walking_ ? olaf_phase_ : 0.0;   // logged in the 'phase' column
        return;
    }
}

// ---------------------------------------------------------------------------------------------------------------------
// arti_h1_olaf (arXiv 2512.16705) support: state estimate, path frame, control input g. Mirrors ArtiH1OlafEnv.

std::array<double, 3> robot::ArtiH1::olaf_project_walk(const std::array<double, 3>& g) const {
    // ArtiH1OlafEnv._walk_blend (arti_h1/olaf_math.hpp)
    return olaf::project_walk(g, olaf_walk_keys_, olaf_walk_range_, olaf_knn_);
}

void robot::ArtiH1::olaf_estimate(const Eigen::Matrix3d& world_R_root, const Eigen::Vector3d& gyro_root,
                                  const Eigen::Vector3d& accel_root, const Eigen::Vector3d& imu_root) {
    // ArtiH1OlafEnv._estimate: contact-aided InEKF with the body origin at the IMU, pelvis axes. The soles s_i are the
    // leg kinematics relative to the IMU. The policy only sees the pelvis relative to the path frame, which is
    // integrated in the same estimator frame, so the unobservable absolute position / yaw drift does not matter.
    std::array<Eigen::Vector3d, 2> s{};
    for (std::size_t i = 0; i < 2; ++i) {
        s[i] = kinematics_->frame_position(foot_frame_ids_[i]) +
               kinematics_->frame_rotation(foot_frame_ids_[i]) * foot_toe_offsets_[i] - imu_root;
    }
    // one filter step, then (first olaf_restart_steps_ estimates) the restart from the MTi-3 attitude, as the env
    const bool restart = !olaf_est_init_ || olaf_est_steps_ < olaf_restart_steps_;
    if (olaf_est_init_) {
        olaf_ekf_.propagate(gyro_root, accel_root, control_dt_);
        std::array<Eigen::Vector3d, 2> rel{olaf_ekf_.R() * s[0], olaf_ekf_.R() * s[1]};
        const double zmin = std::min(rel[0].z(), rel[1].z());
        std::array<bool, 2> contact{};
        for (std::size_t i = 0; i < 2; ++i) contact[i] = rel[i].z() - zmin < olaf_contact_tolerance_;
        olaf_ekf_.correct(s, contact);
    }
    if (restart) olaf_ekf_.reset(world_R_root, s);
    ++olaf_est_steps_;
    olaf_est_init_ = true;
    olaf_R_ = olaf_ekf_.R();
    const Eigen::Vector3d w = gyro_root - olaf_ekf_.gyro_bias();
    olaf_pos_ = olaf_ekf_.p() - olaf_R_ * imu_root;
    olaf_vel_ = olaf_ekf_.v() - olaf_R_ * w.cross(imu_root);
    olaf_contact_ = olaf_ekf_.contact();
    for (std::size_t i = 0; i < 2; ++i) {
        olaf_feet_world_[i] = olaf_ekf_.p() + olaf_R_ * s[i];
        olaf_feet_yaw_[i] = yaw_of(olaf_R_ * kinematics_->frame_rotation(foot_frame_ids_[i]));
    }
    olaf_root_yaw_ = yaw_of(olaf_R_);
    if (restart) olaf_reset_path();
}

void robot::ArtiH1::olaf_reset_path() {
    // the env starts the path frame at the spawned torso (position, heading)
    olaf_path_ = {olaf_pos_.x(), olaf_pos_.y(), olaf_root_yaw_};
    if (!olaf_walking_) olaf_g_ = olaf_g_target_;
}

void robot::ArtiH1::olaf_advance() {
    olaf::AdvanceInput in;
    in.walking = olaf_walking_;
    in.dt = control_dt_;
    in.walk_period = olaf_walk_period_;
    in.g_target = olaf_g_target_;
    in.stand_rate = olaf_stand_rate_;
    in.feet_world = olaf_feet_world_;
    in.feet_yaw = olaf_feet_yaw_;
    in.stand_path_tau = olaf_stand_path_tau_;
    in.pos = olaf_pos_;
    in.root_yaw = olaf_root_yaw_;
    in.path_max_distance = olaf_path_max_distance_;
    in.path_max_yaw = olaf_path_max_yaw_;
    olaf::advance(in, olaf_phase_, olaf_path_, olaf_g_);
}
