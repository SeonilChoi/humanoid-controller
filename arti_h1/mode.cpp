// ArtiH1: state machine: WALK / STAND switching, I3 autonomous mode, protective / emergency stops, control step

#include <algorithm>
#include <array>
#include <cmath>
#include <ctime>
#include <string>
#include <thread>
#include <chrono>
#include <iostream>
#include <stdexcept>

#include "hardware/motor/motor_interface.hpp"
#include "hardware/joy/joy_interface.hpp"
#include "policy/onnx_policy.hpp"

#include "arti_h1/arti_h1.hpp"
#include "arti_h1/arti_h1_common.hpp"

using namespace robot::arti_h1_detail;

template <typename MotorStatus>
void robot::ArtiH1::olaf_switch_reset(const MotorStatus& motor_status) {
    std::array<double, NUM_JOINTS> q{};
    for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
        q[i] = motor_status[joint_id_to_motor_index_.at(kinematics_->joint_id(kPolicyJointNames[i]))].position;
        const double a = olaf::pose_action(q[i], default_pose_[i], olaf_action_scale_[i]);
        previous_actions_[i] = previous_actions2_[i] = previous_actions3_[i] = a;
    }
    q_target_ = q;
    if (olaf_servo_run_) {
        std::lock_guard<std::mutex> lock(olaf_servo_mutex_);
        olaf_q_des_prev_ = q;
        olaf_q_des_ = q;
        olaf_q_filt_ = q;
        olaf_servo_tick_ = olaf::servo_ticks(control_dt_, olaf_actuator_rate_);
    }
}

// Pad / I3 command for this tick: mode (I3), WALK / STAND switching (cross / circle, the stand request until the
// touchdown, safety reactions) and the control input g. Runs in observation() after the state estimate.
void robot::ArtiH1::olaf_update_command(const motor_interface::motor_state_t* motor_status) {
    joy_interface::joy_data_t joy_data{};
    joy_io_->read(joy_data);
    // joystick lost = protective stop: the pad reads as released (zero command, the policy stands). When it is back,
    // its input counts only from neutral: sticks inside the deadzone, cross / circle / START released.
    const bool joy_connected = joy_io_->connected();
    if (!joy_connected) {
        joy_wait_neutral_ = true;
    } else if (joy_wait_neutral_) {
        const auto rest = [this](double v) { return std::abs(v) <= stick_deadzone_; };
        if (rest(joy_data.stick_lx) && rest(joy_data.stick_ly) && rest(joy_data.stick_rx) && rest(joy_data.stick_ry) &&
            !joy_data.cross && !joy_data.circle && !joy_data.start) {
            joy_wait_neutral_ = false;
            std::cout << "[ArtiH1] joystick back at neutral: pad input accepted" << std::endl;
        }
    }
    if (joy_wait_neutral_) joy_data = joy_interface::joy_data_t{};
    // I3 autonomous mode (off unless enabled): the external command replaces the sticks and cross / circle
    const bool external = olaf_update_mode(joy_data, joy_connected && !joy_wait_neutral_);
    const bool new_external = external && external_.revision != external_revision_done_;
    if (external) external_revision_done_ = external_.revision;
    // policy switch on the pad (paper: the Animation Engine switches policies): cross = walk, circle = stand.
    // The WALK policy steps in place at zero stick. A switch resets the action history / servo like the env reset.
    // An emergency stop or the IMU hold ignores both mode buttons; a ToF protective stop ends walking (STAND at the
    // next touchdown, below) and refuses WALK while its cause is present. Nothing happens while standing.
    if (safety_protective_stop_ && olaf_walking_ && !olaf_stand_request_ && !holding_) {
        olaf_stand_request_ = true;
        olaf_stand_request_time_ = 0.0;
        std::cout << "[ArtiH1] olaf: protective stop (ESP32 ToF), STAND at the next touchdown" << std::endl;
    }
    const bool cross_edge = external ? (new_external && external_.policy == kPolicyWalk)
                                     : (joy_data.cross && !olaf_prev_cross_);
    const bool circle_edge = external ? (new_external && external_.policy == kPolicyStand)
                                      : (joy_data.circle && !olaf_prev_circle_);
    const uint32_t request_seq = external ? external_.command_seq : 0;
    if (cross_edge && !olaf_walking_ && !safety_estop_ && !holding_ && safety_block_walk_) {
        std::cout << "[ArtiH1] olaf: WALK refused, ESP32 protective stop cause present (ToF)" << std::endl;
    }
    if (safety_estop_ || holding_) {
        // mode buttons ignored; the policy does not run (control())
    } else if (cross_edge && !olaf_walking_ && !safety_block_walk_) {
        olaf_walking_ = true;
        olaf_phase_ = olaf_walk_start_phase_;   // training: walking episodes from the stance start at this phase
        olaf_reset_path();
        olaf_switch_reset(motor_status);
        ++policy_switches_;
        switch_command_seq_ = request_seq;
        std::cout << "[ArtiH1] olaf: WALK policy" << std::endl;
    } else if (circle_edge && olaf_walking_ && !olaf_stand_request_) {
        olaf_stand_request_ = true;             // switch at the next touchdown (below), stepping at zero velocity
        olaf_stand_request_time_ = 0.0;
        olaf_request_seq_ = request_seq;
        std::cout << "[ArtiH1] olaf: STAND requested (switch at the next touchdown)" << std::endl;
    }
    const bool both_down = olaf_contact_[0] && olaf_contact_[1];
    bool stand_now = false;
    if (olaf_stand_request_) {
        olaf_stand_request_time_ += control_dt_;
        const bool touchdown = both_down && !olaf_both_down_prev_;
        const bool timeout = olaf_stand_request_time_ >= olaf_stand_switch_timeout_;
        stand_now = touchdown || timeout;
        if (timeout && !touchdown) std::cout << "[ArtiH1] olaf: no touchdown within the timeout, STAND anyway" << std::endl;
    }
    olaf_both_down_prev_ = both_down;
    if (stand_now) {
        olaf_stand_request_ = false;
        olaf_walking_ = false;
        olaf_stand_switch_ = true;              // g = the current stick target below (env: g = g_target at reset)
        olaf_reset_path();                      // training: standing episodes from mid-stride start at the torso
        olaf_switch_reset(motor_status);
        ++policy_switches_;
        switch_command_seq_ = olaf_request_seq_;
        std::cout << "[ArtiH1] olaf: STAND policy" << std::endl;
    }
    olaf_prev_cross_ = joy_data.cross;
    olaf_prev_circle_ = joy_data.circle;
    const auto dead = [this](double v) { return std::abs(v) < stick_deadzone_ ? 0.0 : v; };
    // stick in [-1, 1] -> [min, max] of the training range (0 stays 0)
    const auto span = [](double v, const std::array<double, 2>& r) { return v >= 0.0 ? v * r[1] : -v * r[0]; };
    if (olaf_walking_ && olaf_stand_request_) {
        const auto p = olaf_project_walk({0.0, 0.0, 0.0});   // stop request: step in place until the touchdown
        olaf_g_ = {p[0], p[1], p[2], 0.0};
        command_ = p;
    } else if (olaf_walking_) {
        std::array<double, 3> g{span(dead(joy_data.stick_ly), olaf_walk_range_[0]),
                                span(-dead(joy_data.stick_lx), olaf_walk_range_[1]),
                                span(-dead(joy_data.stick_rx), olaf_walk_range_[2])};
        if (external) {
            for (std::size_t i = 0; i < 3; ++i) {
                g[i] = std::clamp(external_.walk[i], olaf_walk_range_[i][0], olaf_walk_range_[i][1]);
            }
        }
        const auto p = olaf_project_walk(g);   // onto the reference coverage, as the env samples g
        olaf_g_ = {p[0], p[1], p[2], 0.0};
        command_ = p;
    } else {
        // left stick: pitch (push = nose down, +pitch) / roll (right = lean right, +roll), right stick: yaw (right =
        // turn right, -yaw) / height (up = higher, +dz); same Euler ZYX convention as the IK grid
        // stick shaping: deadzone without a step at its edge, then expo (fine control near the centre)
        const auto shape = [this](double v) {
            const double m = std::abs(v);
            if (m < stick_deadzone_) return 0.0;
            const double x = std::copysign(std::min(1.0, (m - stick_deadzone_) / (1.0 - stick_deadzone_)), v);
            return (1.0 - olaf_stand_stick_expo_) * x + olaf_stand_stick_expo_ * x * x * x;
        };
        std::array<double, 4> raw{span(shape(joy_data.stick_ry), olaf_stand_range_[0]),
                                  span(shape(joy_data.stick_lx), olaf_stand_range_[1]),
                                  span(shape(joy_data.stick_ly), olaf_stand_range_[2]),
                                  span(-shape(joy_data.stick_rx), olaf_stand_range_[3])};
        if (external) {
            for (std::size_t i = 0; i < 4; ++i) {
                raw[i] = std::clamp(external_.stand[i], olaf_stand_range_[i][0], olaf_stand_range_[i][1]);
            }
        }
        if (olaf_stand_switch_ || olaf_stand_target_tau_ <= 0.0) {
            olaf_g_target_filt_ = raw;
        } else {
            const double a = 1.0 - std::exp(-control_dt_ / olaf_stand_target_tau_);
            for (std::size_t i = 0; i < 4; ++i) olaf_g_target_filt_[i] += a * (raw[i] - olaf_g_target_filt_[i]);
        }
        olaf_g_target_ = olaf_g_target_filt_;   // then followed at stand_command_rate (olaf_advance)
        if (olaf_stand_switch_) olaf_g_ = olaf_g_target_;
        olaf_stand_switch_ = false;
        command_ = {0.0, 0.0, 0.0};
    }
}

void robot::ArtiH1::safe_stop(const std::string& reason) {
    olaf_servo_stop();
    for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
        motor_command_[i] = motor_interface::motor_command_t{};
        motor_command_[i].kd = policy_kd_[i];
    }
    if (motor_io_->is_running()) {
        motor_io_->write(motor_command_);
        std::this_thread::sleep_for(std::chrono::milliseconds(50));   // let every master send the damping command
    }
    if (log_file_ != nullptr) std::fflush(log_file_);
    throw std::runtime_error("[ArtiH1::control] " + reason);
}

int robot::ArtiH1::fault_status() const {
    int status = 0;
    if (imu_stale_) status |= FAULT_IMU;
    if (motor_io_->comm_fault()) status |= FAULT_MOTOR_COMM;
    if (!joy_io_->connected()) status |= FAULT_JOY;
    return status;
}

void robot::ArtiH1::report_faults(int status) {
    const int previous = fault_ & ~(FAULT_HOLDING | FAULT_SAFETY_ESTOP | FAULT_SAFETY_PROTECTIVE);   // own messages
    if (status == previous) return;
    const double t = log_start_ == std::chrono::steady_clock::time_point{} ? 0.0
                     : std::chrono::duration<double>(std::chrono::steady_clock::now() - log_start_).count();
    const auto say = [&](int bit, const char* what) {
        if ((status & bit) && !(previous & bit)) std::cerr << "[ArtiH1] t=" << t << " s FAULT: " << what << std::endl;
        if (!(status & bit) && (previous & bit)) std::cerr << "[ArtiH1] t=" << t << " s cleared: " << what << std::endl;
    };
    say(FAULT_IMU, "IMU samples stopped changing (MTi-3 disconnected?)");
    say(FAULT_MOTOR_COMM, "motor link (see the [MotorManager] / [UnitreeMaster] messages)");
    say(FAULT_JOY, "joystick lost (protective stop: zero command, the policy stands; pad input again from neutral)");
    if (log_file_ != nullptr) std::fflush(log_file_);
}

void robot::ArtiH1::hold_control() {
    const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - hold_start_).count();
    const double alpha = fault_settle_time_ > 0.0 ? std::min(1.0, t / fault_settle_time_) : 0.0;
    for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
        q_target_[i] = hold_from_[i] + alpha * (default_pose_[i] - hold_from_[i]);
        const auto motor_index = joint_id_to_motor_index_.at(kinematics_->joint_id(kPolicyJointNames[i]));
        motor_command_[motor_index].position = q_target_[i];
        motor_command_[motor_index].kp = policy_kp_[motor_index];
        motor_command_[motor_index].kd = policy_kd_[motor_index];
    }
    motor_io_->write(motor_command_);
    if (log_file_ != nullptr) write_log_row();
}

void robot::ArtiH1::imu_hold_release() {
    // like a switch to STAND (env reset): a(t) history and servo from the measured pose; the state estimate and the
    // own attitude filter restart from the IMU, since they ran on the frozen samples during the hold. No task resumes:
    // the I3 mode already went back to joystick when the hold started.
    const bool was_walking = olaf_walking_;
    holding_ = false;
    olaf_walking_ = false;
    olaf_stand_request_ = false;
    olaf_stand_switch_ = true;   // g = the current stick target (olaf_update_command)
    attitude_initialized_ = false;
    olaf_est_init_ = false;
    olaf_est_steps_ = 0;
    olaf_switch_reset(last_motor_status_);
    if (olaf_servo_run_) {
        std::lock_guard<std::mutex> lock(olaf_servo_mutex_);
        olaf_servo_walking_ = false;
        olaf_servo_active_ = true;   // the servo holds the measured pose until the next q_des
    }
    if (was_walking) {
        ++policy_switches_;
        switch_command_seq_ = 0;
    }
    std::cerr << "[ArtiH1] IMU fresh for " << imu_recover_time_ << " s: protective stop released, STAND policy"
              << std::endl;
}

void robot::ArtiH1::emergency_stop(const std::string& reason) {
    if (!safety_link_) safe_stop(reason + "; no safety link: joints damped, controller stopped.");
    safety_enter_estop(reason.c_str());
}

void robot::ArtiH1::control() {
    const int status = fault_status();
    report_faults(status);
    // emergency stop causes: a fall (real cos(tilt) of the pelvis) and a lost motor link
    if (!safety_estop_) {
        if (!observation_.empty() && true_tilt_cos_ < std::cos(max_tilt_)) {
            fallen_ = true;
            emergency_stop("pelvis tilt " +
                           std::to_string(std::acos(std::clamp(true_tilt_cos_, -1.0, 1.0)) * 180.0 / PI) +
                           " deg > max_tilt: fallen");
        } else if (status & FAULT_MOTOR_COMM) {
            emergency_stop("motor link lost");
        }
    }
    // emergency stop (latched): motor power is off or being cut, so no policy and no hold may command the motors as
    // if powered. Zero command (kp 0, kd 0) on every joint; keep running and logging until Ctrl+C.
    if (safety_estop_) {
        for (std::size_t i = 0; i < NUM_JOINTS; ++i) motor_command_[i] = motor_interface::motor_command_t{};
        motor_io_->write(motor_command_);
        fault_ = status | (holding_ ? FAULT_HOLDING : 0) | safety_fault_bits();
        if (log_file_ != nullptr) write_log_row();
        return;
    }
    // IMU lost = protective stop: stop the policy and hold the pose (power on), keep running and logging; the hold
    // ends by itself once the IMU has been fresh for imu_recover_time
    const auto now = std::chrono::steady_clock::now();
    if (imu_stale_) imu_stale_seen_ = now;
    if (imu_stale_ && !holding_) {
        holding_ = true;
        hold_from_ = q_target_;
        if (olaf_obs_ && olaf_servo_run_) {
            // the hold writes the motor commands from here on; under the servo lock, so a servo write cannot land after
            // it. Before the servo has started q_target_ is still the standing pose (olaf_q_filt_ is not set yet).
            std::lock_guard<std::mutex> lock(olaf_servo_mutex_);
            olaf_servo_active_ = false;
            hold_from_ = olaf_q_filt_;
        }
        hold_start_ = now;
        std::cerr << "[ArtiH1] protective stop (IMU lost): policy stopped, holding the pose (settle to the default"
                  << " stance over " << fault_settle_time_ << " s); STAND again once the IMU is fresh for "
                  << imu_recover_time_ << " s." << std::endl;
    }
    fault_ = status | (holding_ ? FAULT_HOLDING : 0) | safety_fault_bits();
    if (holding_) {
        hold_control();
        if (!imu_stale_ && std::chrono::duration<double>(now - imu_stale_seen_).count() >= imu_recover_time_) {
            imu_hold_release();
        }
        return;
    }
    if (!observation_.empty()) {
        // action_ = q_des (rad, policy order): default pose + scaled action + nominal gait at the next clock
        // phase, clamped to the training joint limits (hip_roll +-15 deg).
        controller::OnnxPolicy* active = walk_policy_;
        if (olaf_obs_ && !olaf_walking_) active = olaf_stand_controller_.get();
        active->update(observation_, action_);
        if (olaf_obs_) {
            // q_des goes to the servo thread (first-order hold, slew limit, low-pass at the actuator rate). On the first
            // step the servo starts from q_target_ = the default pose the robot stands in (the env resets q_des, its
            // history and the filter to the reset pose and ramps from there), so the first q_des is ramped, not jumped.
            const auto& actions = active->policy_actions();
            if (actions.size() != NUM_JOINTS) {
                throw std::runtime_error("[ArtiH1::control] The ONNX model has no 'actions' output (needs export_onnx.py).");
            }
            if (!olaf_servo_run_) olaf_servo_start();
            std::copy(action_.begin(), action_.end(), q_target_.begin());
            olaf_servo_set(q_target_);
            previous_actions3_ = previous_actions2_;
            previous_actions2_ = previous_actions_;
            std::copy(actions.begin(), actions.end(), previous_actions_.begin());
            if (log_file_ != nullptr) write_log_row();
            olaf_advance();   // ArtiH1OlafEnv._pre_physics_step: phase, path frame, standing g follow
            return;
        }
    }
    motor_io_->write(motor_command_);
}

// ---------------------------------------------------------------------------------------------------------------------
// I3 autonomous mode (ROS 2 controller node)

void robot::ArtiH1::enable_autonomous_mode(bool on, double pad_threshold) {
    if (on && !olaf_obs_) {
        std::cout << "[ArtiH1] autonomous mode needs policy.observation olaf; it stays off." << std::endl;
        on = false;
    }
    autonomous_allowed_ = on;
    pad_threshold_ = pad_threshold;
    if (!on) autonomous_ = false;
    if (on) std::cout << "[ArtiH1] autonomous mode available: START in stand-neutral toggles it." << std::endl;
}

bool robot::ArtiH1::olaf_update_mode(const joy_interface::joy_data_t& joy, bool joy_ok) {
    const bool start_edge = joy_ok && joy.start && !prev_start_;
    prev_start_ = joy_ok && joy.start;
    if (!autonomous_allowed_) return false;

    const double th = pad_threshold_;
    const bool sticks_neutral = std::abs(joy.stick_lx) < th && std::abs(joy.stick_ly) < th &&
                                std::abs(joy.stick_rx) < th && std::abs(joy.stick_ry) < th;
    // any pad input except START (a lost pad reads as released, checked separately)
    const bool pad_active = joy_ok && (!sticks_neutral || joy.square || joy.circle || joy.triangle || joy.cross ||
                                       joy.l1 || joy.r1 || joy.l2 || joy.r2 || joy.select || joy.center ||
                                       std::abs(joy.dpad_x) >= 0.5 || std::abs(joy.dpad_y) >= 0.5);

    const auto leave = [this](const char* why) {
        autonomous_ = false;
        external_ = ExternalCommand{};
        if (olaf_walking_ && !olaf_stand_request_) {
            olaf_stand_request_ = true;   // stand at the next touchdown, as after circle
            olaf_stand_request_time_ = 0.0;
            olaf_request_seq_ = 0;
        }
        std::cout << "[ArtiH1] joystick mode (" << why << ")" << std::endl;
    };

    if (autonomous_) {
        if (safety_estop_) {
            leave("emergency stop");
        } else if (holding_) {
            leave("IMU hold");
        } else if (!joy_ok) {
            leave("pad lost");
        } else if (pad_active) {
            leave("pad input");
        } else if (start_edge) {
            leave("START");
        }
        return autonomous_;
    }

    if (start_edge) {
        const bool stand_neutral = !olaf_walking_ && !olaf_stand_request_ && sticks_neutral;
        if (safety_estop_ || holding_) {
            std::cout << "[ArtiH1] autonomous mode refused: emergency stop or IMU hold" << std::endl;
        } else if (!stand_neutral) {
            std::cout << "[ArtiH1] autonomous mode refused: stand still with the sticks released first" << std::endl;
        } else {
            autonomous_ = true;
            external_revision_done_ = external_.revision;   // act only on targets that arrive from now on
            std::cout << "[ArtiH1] autonomous mode: the I3 command drives the robot; any pad input takes over" << std::endl;
        }
    }
    return autonomous_;
}

robot::ArtiH1::Status robot::ArtiH1::status() const {
    Status s;
    s.autonomous = autonomous_;
    s.policy = olaf_walking_ ? kPolicyWalk : kPolicyStand;
    s.switching = olaf_stand_request_;
    s.estop = safety_estop_;
    s.protective_stop = safety_protective_stop_ || safety_block_walk_ || holding_ || joy_wait_neutral_;
    s.fallen = fallen_;
    double err = 0.0;
    for (std::size_t i = 0; i < 4; ++i) err = std::max(err, std::abs(olaf_g_[i] - olaf_g_target_[i]));
    s.pose_settled = !olaf_walking_ && !olaf_stand_request_ && err < 0.01;
    s.cmd = command_;
    s.meas = olaf_meas_;
    s.policy_switches = policy_switches_;
    s.switch_command_seq = switch_command_seq_;
    return s;
}
