// ArtiH1: action post-processing: the servo thread (first-order hold, slew limit, low-pass at the actuator rate)

#include <algorithm>
#include <array>
#include <cmath>
#include <ctime>
#include <string>
#include <thread>
#include <chrono>
#include <iostream>
#include <stdexcept>

#include <mutex>

#include "hardware/motor/motor_interface.hpp"

#include "arti_h1/arti_h1.hpp"
#include "arti_h1/arti_h1_common.hpp"

using namespace robot::arti_h1_detail;

// ---------------------------------------------------------------------------------------------------------------------
// olaf runtime chain (paper Sec. VII-C): ArtiH1OlafEnv._apply_action at the actuator rate

void robot::ArtiH1::olaf_servo_set(const std::array<double, 12>& q_des) {
    std::lock_guard<std::mutex> lock(olaf_servo_mutex_);
    // the new ramp starts where the current one is (= the previous q_des after the 12 ticks of a control period, as in
    // the env); if the 50 Hz loop and the servo drift apart (11 or 13 ticks) the hold input stays continuous
    const int n = olaf::servo_ticks(control_dt_, olaf_actuator_rate_);
    const double k = static_cast<double>(std::min(olaf_servo_tick_, n)) / n;
    for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
        olaf_q_des_prev_[i] = olaf_q_des_prev_[i] + k * (olaf_q_des_[i] - olaf_q_des_prev_[i]);
    }
    olaf_q_des_ = q_des;
    olaf_servo_walking_ = olaf_walking_;
    olaf_servo_tick_ = 0;
}

void robot::ArtiH1::olaf_servo_start() {
    {
        // the env resets q_des / its history / the filter to the reset joint target (the default pose here)
        std::lock_guard<std::mutex> lock(olaf_servo_mutex_);
        olaf_q_des_prev_ = q_target_;
        olaf_q_des_ = q_target_;
        olaf_q_filt_ = q_target_;
        olaf_servo_tick_ = 0;
    }
    olaf_servo_active_ = true;
    olaf_servo_run_ = true;
    olaf_servo_thread_ = std::thread(&ArtiH1::olaf_servo_loop, this);
}

void robot::ArtiH1::shutdown_servo() { olaf_servo_stop(); }

void robot::ArtiH1::olaf_servo_stop() {
    olaf_servo_active_ = false;
    olaf_servo_run_ = false;
    if (olaf_servo_thread_.joinable()) olaf_servo_thread_.join();
}

void robot::ArtiH1::olaf_servo_loop() {
    const auto period = std::chrono::nanoseconds(static_cast<long long>(std::llround(1e9 / olaf_actuator_rate_)));
    const int n = olaf::servo_ticks(control_dt_, olaf_actuator_rate_);
    const double alpha_walk = olaf::lowpass_alpha(olaf_lowpass_hz_, olaf_actuator_rate_);
    const double alpha_stand = olaf::lowpass_alpha(olaf_stand_lowpass_hz_, olaf_actuator_rate_);
    const double slew = olaf::slew_per_tick(olaf_rate_limit_, olaf_actuator_rate_);
    motor_interface::motor_command_t cmd[motor_interface::MAX_MOTORS]{};
    std::array<double, NUM_JOINTS> q{};
    auto next = std::chrono::steady_clock::now();
    while (olaf_servo_run_) {
        next += period;
        std::this_thread::sleep_until(next);
        const auto now = std::chrono::steady_clock::now();
        if (next < now - period) next = now;   // overrun: do not try to catch up
        if (!olaf_servo_active_) continue;
        {
            std::lock_guard<std::mutex> lock(olaf_servo_mutex_);
            const double alpha = olaf_servo_walking_ ? alpha_walk : alpha_stand;   // per policy (stand may be slower)
            olaf::servo_tick(olaf_servo_tick_, n, slew, alpha, olaf_q_des_prev_, olaf_q_des_, olaf_q_filt_);
            q = olaf_q_filt_;
        }
        for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
            const auto motor_index = joint_id_to_motor_index_.at(kinematics_->joint_id(kPolicyJointNames[i]));
            cmd[motor_index].position = q[i];
            cmd[motor_index].kp = policy_kp_[motor_index];
            cmd[motor_index].kd = policy_kd_[motor_index];
        }
        std::lock_guard<std::mutex> lock(olaf_servo_mutex_);   // the hold hand-off clears the flag under this lock
        if (olaf_servo_active_) motor_io_->write(cmd);
    }
}
