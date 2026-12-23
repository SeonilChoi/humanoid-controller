// ArtiH1: start-up (homing to the stoppers, move to the default pose, IMU calibration) and the limp home-offset check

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

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "hardware/motor/motor_interface.hpp"
#include "hardware/imu/sensor_interface.hpp"
#include "hardware/imu/imu.hpp"

#include "arti_h1/arti_h1.hpp"
#include "arti_h1/arti_h1_common.hpp"

using namespace robot::arti_h1_detail;

void robot::ArtiH1::initialize() {
    for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
        motor_command_[i] = motor_interface::motor_command_t{};
    }
    motor_io_->write(motor_command_);
    safety_sleep(std::chrono::milliseconds(100));   // keeps the safety heartbeat alive

    for (const auto& motor : motors_) {
        home(motor.index);
    }

    // homed motors hold 0.0 with weak gains (homing_hold_kp / homing_hold_kd); now move to the policy's default
    // pose with the policy gains, so the first q_des does not jump.
    motor_interface::motor_state_t motor_status[NUM_JOINTS]{};
    motor_io_->read(motor_status);
    std::array<double, NUM_JOINTS> start{};
    std::array<double, NUM_JOINTS> goal{};
    for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
        const auto motor_index = joint_id_to_motor_index_.at(kinematics_->joint_id(kPolicyJointNames[i]));
        start[motor_index] = motor_status[motor_index].position;
        goal[motor_index] = default_pose_[i];
    }
    const auto begin = std::chrono::steady_clock::now();
    const double duration = std::chrono::duration<double>(STAND_UP_TIME).count();
    auto next_wakeup = begin;
    while (true) {
        const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
        const double alpha = std::min(1.0, t / duration);
        for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
            motor_command_[i].position = start[i] + (goal[i] - start[i]) * alpha;
            motor_command_[i].kp = policy_kp_[i];
            motor_command_[i].kd = policy_kd_[i];
        }
        motor_io_->write(motor_command_);
        if (alpha >= 1.0) break;
        next_wakeup += HOMING_PERIOD;
        std::this_thread::sleep_until(next_wakeup);
        safety_service_or_throw();   // heartbeat; a power loss aborts the start-up
    }

    // 10-28 15:19 observe log (joints still to 0.01 deg): the MTi-3 roll / pitch started 3-4 deg away from the
    // accelerometer tilt and took ~80 s to converge onto it, and the gyro read a constant bias of up to 1 deg/s
    // (training randomizes +-0.57 deg/s). Hold the default pose still: average the gyro bias (subtracted in
    // observation()), then wait until the IMU attitude agrees with the accelerometer before the policy starts.
    if (imu_still_time_ > 0.0) {
        imu_io_->no_rotation_update(imu_sensor_index_, static_cast<uint16_t>(std::lround(imu_still_time_)));
        std::cout << "[ArtiH1::initialize] IMU calibration: keep the robot still ..." << std::endl;

        const auto tilt = [](const sensor_interface::imu_data_t& d, double& qr, double& qp, double& ar, double& ap) {
            const Eigen::Quaterniond q(d.orientation[0], d.orientation[1], d.orientation[2], d.orientation[3]);
            const Eigen::Vector3d g = q.normalized().toRotationMatrix().transpose() * Eigen::Vector3d::UnitZ();
            qr = std::atan2(g.y(), g.z()) * 180.0 / PI;
            qp = -std::asin(std::clamp(g.x(), -1.0, 1.0)) * 180.0 / PI;
            const double* a = d.linear_acceleration;
            ar = std::atan2(a[1], a[2]) * 180.0 / PI;
            ap = std::atan2(-a[0], std::hypot(a[1], a[2])) * 180.0 / PI;
        };

        constexpr auto kPeriod = std::chrono::milliseconds(10);
        const auto begin = std::chrono::steady_clock::now();
        auto next = begin;
        std::array<double, 3> gyro_sum{};
        std::size_t gyro_count = 0;
        double agree_since = -1.0;
        double last_print = 0.0;
        while (true) {
            next += kPeriod;
            std::this_thread::sleep_until(next);
            safety_service_or_throw();   // heartbeat; a power loss aborts the start-up
            const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
            sensor_interface::imu_data_t d{};
            imu_io_->read(imu_sensor_index_, d);
            if (t < imu_still_time_) {
                for (std::size_t i = 0; i < 3; ++i) gyro_sum[i] += d.angular_velocity[i];
                ++gyro_count;
                continue;
            }
            double qr, qp, ar, ap;
            tilt(d, qr, qp, ar, ap);
            const double err = std::max(std::abs(qr - ar), std::abs(qp - ap));
            if (err <= imu_converge_tolerance_) {
                if (agree_since < 0.0) agree_since = t;
            } else {
                agree_since = -1.0;
            }
            if (t - last_print >= 5.0) {
                last_print = t;
                std::printf("[ArtiH1::initialize] %5.1f s  IMU roll %+.2f pitch %+.2f | accel roll %+.2f pitch %+.2f deg"
                            "  (temp %.1f C)\n", t, qr, qp, ar, ap, d.temperature);
            }
            if (agree_since >= 0.0 && t - agree_since >= 1.0) break;
            if (t >= imu_converge_timeout_) {
                std::cerr << "[ArtiH1::initialize] WARNING: IMU attitude still " << err
                          << " deg away from the accelerometer after " << t << " s; starting anyway." << std::endl;
                break;
            }
        }
        for (std::size_t i = 0; i < 3; ++i) imu_gyro_bias_[i] = gyro_count > 0 ? gyro_sum[i] / gyro_count : 0.0;
        std::printf("[ArtiH1::initialize] IMU ready: gyro bias (%+.3f %+.3f %+.3f) deg/s removed from the observation\n",
                    imu_gyro_bias_[0] * 180.0 / PI, imu_gyro_bias_[1] * 180.0 / PI, imu_gyro_bias_[2] * 180.0 / PI);
    }
    attitude_initialized_ = false;
    imu_sample_time_ = std::chrono::steady_clock::now();
    gait_phase_ = initial_gait_phase_;
    previous_actions_.fill(0.0);
    previous_actions2_.fill(0.0);
    previous_actions3_.fill(0.0);
    q_target_ = default_pose_;   // the env resets its joint target to the default pose
    // olaf: start standing (nominal standing reference = the default stance), estimator re-anchors on the first step
    olaf_walking_ = false;
    olaf_stand_request_ = false;
    olaf_both_down_prev_ = true;
    olaf_est_init_ = false;
    olaf_est_steps_ = 0;
    olaf_g_.fill(0.0);
    olaf_g_target_.fill(0.0);
    olaf_g_target_filt_.fill(0.0);
    olaf_phase_ = olaf_walk_start_phase_;
}

void robot::ArtiH1::home(uint8_t index) {
    const auto& homing = motor_io_->homing(index);
    const double dt = std::chrono::duration<double>(HOMING_PERIOD).count();

    motor_interface::motor_state_t motor_status[NUM_JOINTS]{};
    motor_io_->read(motor_status);

    // only the homing motor is driven, already homed motors hold 0.0, the rest stay passive
    double target = motor_status[index].position;
    motor_command_[index].position = target;
    motor_command_[index].kp = homing.kp;
    motor_command_[index].kd = homing.kd;
    motor_io_->write(motor_command_);

    double velocity = 0.0;
    int stall_count = 0;
    int debug_count = 0;

    const auto start = std::chrono::steady_clock::now();
    auto next_wakeup = start;

    while (stall_count < HOMING_STALL_COUNT) {
        next_wakeup += HOMING_PERIOD;
        std::this_thread::sleep_until(next_wakeup);
        safety_service_or_throw();   // heartbeat; a power loss aborts the start-up
        // homing must not run on stale states (a frozen reading looks like a stall and sets a wrong zero)
        if (!motor_io_->is_running() || motor_io_->comm_fault()) {
            throw std::runtime_error("[ArtiH1::home] Motor communication stopped on motor index " + std::to_string(index) + ".");
        }

        const auto elapsed = std::chrono::steady_clock::now() - start;
        if (elapsed > HOMING_TIMEOUT) {
            motor_command_[index] = motor_interface::motor_command_t{};
            motor_io_->write(motor_command_);
            throw std::runtime_error("[ArtiH1::home] Timeout on motor index " + std::to_string(index) + ".");
        }

        motor_io_->read(motor_status);
        const double position = motor_status[index].position;

        // move the target slowly, but never more than HOMING_MAX_LEAD ahead of the motor,
        // so the force at the stopper stays around kp * HOMING_MAX_LEAD
        target += homing.direction * homing.velocity * dt;
        if (homing.direction * (target - position) > HOMING_MAX_LEAD) {
            target = position + homing.direction * HOMING_MAX_LEAD;
        }
        motor_command_[index].position = target;
        motor_io_->write(motor_command_);

        // stalled against the stopper: pushing in the homing direction but not moving
        velocity += HOMING_VELOCITY_FILTER * (motor_status[index].velocity - velocity);
        const double torque = motor_status[index].torque * homing.direction;

        if (++debug_count % 10 == 0) {
            std::cout << "[ArtiH1::home] index " << static_cast<int>(index)
                      << " target " << target
                      << " position " << position
                      << " velocity " << velocity
                      << " torque " << motor_status[index].torque << std::endl;
        }

        if (elapsed > HOMING_SETTLE_TIME &&
            torque >= homing.torque_threshold &&
            std::abs(velocity) <= homing.velocity_threshold) {
            ++stall_count;
        } else {
            stall_count = 0;
        }
    }

    // damping only while the offset changes: a position hold would jump when the position frame shifts
    motor_command_[index] = motor_interface::motor_command_t{};
    motor_command_[index].kd = homing.hold_kd;
    motor_io_->write(motor_command_);

    motor_io_->set_homing_offset(index);
    safety_sleep(std::chrono::milliseconds(100));

    std::cout << "[ArtiH1::home] Motor index " << static_cast<int>(index) << " homed." << std::endl;

    // move from the stopper (homing offset) to 0.0
    motor_io_->read(motor_status);
    target = motor_status[index].position;

    motor_command_[index].position = target;
    motor_command_[index].kp = homing.zero_kp;
    motor_command_[index].kd = homing.zero_kd;
    motor_io_->write(motor_command_);

    const double step = homing.velocity * dt;
    next_wakeup = std::chrono::steady_clock::now();

    while (target != 0.0) {
        next_wakeup += HOMING_PERIOD;
        std::this_thread::sleep_until(next_wakeup);
        safety_service_or_throw();   // heartbeat; a power loss aborts the start-up
        // homing must not run on stale states (a frozen reading looks like a stall and sets a wrong zero)
        if (!motor_io_->is_running() || motor_io_->comm_fault()) {
            throw std::runtime_error("[ArtiH1::home] Motor communication stopped on motor index " + std::to_string(index) + ".");
        }

        target = std::abs(target) <= step ? 0.0 : target - std::copysign(step, target);
        motor_command_[index].position = target;
        motor_io_->write(motor_command_);
    }

    // wait until the motor actually reaches 0.0
    const auto zero_start = std::chrono::steady_clock::now();

    while (true) {
        std::this_thread::sleep_for(HOMING_PERIOD);
        safety_service_or_throw();   // heartbeat; a power loss aborts the start-up
        // homing must not run on stale states (a frozen reading looks like a stall and sets a wrong zero)
        if (!motor_io_->is_running() || motor_io_->comm_fault()) {
            throw std::runtime_error("[ArtiH1::home] Motor communication stopped on motor index " + std::to_string(index) + ".");
        }

        motor_io_->read(motor_status);

        if (std::abs(motor_status[index].position) <= HOMING_ZERO_TOLERANCE) break;

        if (std::chrono::steady_clock::now() - zero_start > HOMING_ZERO_TIMEOUT) {
            motor_command_[index] = motor_interface::motor_command_t{};
            motor_io_->write(motor_command_);
            throw std::runtime_error("[ArtiH1::home] Motor index " + std::to_string(index) +
                                     " did not reach zero, position " + std::to_string(motor_status[index].position) + ".");
        }
    }

    std::cout << "[ArtiH1::home] Motor index " << static_cast<int>(index)
              << " moved to zero, position " << motor_status[index].position << std::endl;

    // keep holding 0.0 with weak gains
    motor_command_[index].position = 0.0;
    motor_command_[index].kp = homing.hold_kp;
    motor_command_[index].kd = homing.hold_kd;
    motor_io_->write(motor_command_);
}

void robot::ArtiH1::set_no_torque() {
    for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
        const auto motor_index = joint_id_to_motor_index_.at(kinematics_->joint_id(kPolicyJointNames[i]));
        motor_command_[motor_index].kp = 0.0;
        motor_command_[motor_index].kd = policy_kd_[motor_index];
    }
    motor_io_->write(motor_command_);
    no_torque_ = true;
    limp_stats_init_ = false;
    std::cout << "[ArtiH1] no_torque: all leg motors kp 0 (damping only). Put the robot on the jig (pose policy.jig_pose,"
                 " not the joint zero); copy the suggested homing_offset into motor.yaml once the numbers are steady."
              << std::endl;
}

void robot::ArtiH1::update_limp_stats() {
    if (!no_torque_) return;
    constexpr double kAlpha = 1.0 / 120.0;   // ~2 s at 60 Hz
    for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
        const auto motor_index = joint_id_to_motor_index_.at(kinematics_->joint_id(kPolicyJointNames[i]));
        const double q = last_motor_status_[motor_index].position;
        limp_mean_pos_[i] = limp_stats_init_ ? limp_mean_pos_[i] + kAlpha * (q - limp_mean_pos_[i]) : q;
    }
    limp_stats_init_ = true;
}

void robot::ArtiH1::print_limp_report() const {
    if (!no_torque_ || !limp_stats_init_) return;
    constexpr double DEG = 180.0 / PI;
    std::printf("\n[no-torque] ~2 s averages; error = reading - jig pose (should be 0)\n");
    std::printf("[no-torque] joint         reading(deg)  jig(deg)  error(deg)  motor id  homing_offset now -> suggested"
                "   | right-left(deg)\n");
    // policy order is (left, right) pairs: hip_yaw, hip_roll, hip_pitch, knee, ankle_pitch, ankle_roll
    // after homing the reading is raw - (raw_at_stopper - homing_offset): a reading too high by e needs offset - e
    for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
        const double q = limp_mean_pos_[i];
        const double error = q - jig_pose_[i];
        const auto motor_index = joint_id_to_motor_index_.at(kinematics_->joint_id(kPolicyJointNames[i]));
        const double offset = motor_io_->homing(motor_index).offset;
        std::printf("[no-torque]   %-18s %+8.2f   %+8.2f   %+8.2f      %2d        %+.4f -> %+.4f", kPolicyJointNames[i],
                    q * DEG, jig_pose_[i] * DEG, error * DEG, static_cast<int>(motor_index) + 1, offset, offset - error);
        if (i % 2 == 1) std::printf("   | %+8.2f", (q - limp_mean_pos_[i - 1]) * DEG);
        std::printf("\n");
    }
    std::fflush(stdout);
}
