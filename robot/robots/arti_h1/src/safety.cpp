// ArtiH1: ESP32 safety link: heartbeat, host state, operator combos, emergency-stop latch, ToF protective stop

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

#include "joy/core/joy_interface.hpp"
#include "safety/safety_link.hpp"

#include "arti_h1/arti_h1.hpp"
#include "arti_h1_common.hpp"

using namespace robot::arti_h1_detail;

// ---------------------------------------------------------------------------------------------------------------------
// ESP32 safety link (hardware/safety): heartbeat, host state, operator combos and the ESP_STATUS reactions

void robot::ArtiH1::safety_start() {
    if (safety_link_) safety_link_->start();
}

void robot::ArtiH1::safety_stop() {
    if (safety_link_) safety_link_->stop();
}

void robot::ArtiH1::safety_sleep(std::chrono::milliseconds duration) {
    if (!safety_link_) {
        std::this_thread::sleep_for(duration);
        return;
    }
    constexpr auto kTick = std::chrono::milliseconds(20);
    const auto end = std::chrono::steady_clock::now() + duration;
    while (true) {
        safety_service_or_throw();
        const auto now = std::chrono::steady_clock::now();
        if (now >= end) break;
        std::this_thread::sleep_for(std::min<std::chrono::steady_clock::duration>(kTick, end - now));
    }
}

bool robot::ArtiH1::wait_for_motor_power(const std::function<bool()>& keep_running) {
    if (!safety_link_) return true;
    const auto& cfg = safety_link_->config();
    std::cout << "[ArtiH1] waiting for motor power from the ESP32 safety board. Release the e-stops, then hold"
              << " L1 + R1 + triangle (F710: LB + RB + Y) for " << cfg.rearm_hold_ms << " ms to re-arm. Ctrl+C to quit."
              << std::endl;
    constexpr auto kPeriod = std::chrono::milliseconds(20);
    constexpr auto kPrintPeriod = std::chrono::seconds(3);
    const auto motor_timeout = std::chrono::duration<double>(cfg.motor_power_timeout);
    auto next = std::chrono::steady_clock::now();
    auto last_print = next - kPrintPeriod;
    auto armed_since = next;
    bool armed = false;
    while (keep_running()) {
        safety_service();
        const auto& v = safety_view_;
        if (v.hello_seen && !v.compatible) {
            throw std::runtime_error("[ArtiH1] safety link incompatible: ESP32 protocol major " +
                                     std::to_string(v.hello.proto_major) + ", controller " + std::to_string(PROTO_MAJOR) +
                                     ". Motor power is never requested; update the firmware or the controller.");
        }
        const bool on = safety_healthy_ && v.status.state == safety::ST_ARMED && v.status.coil != 0 &&
                        (v.status.stop_flags & safety::STOP_POWER_OFF) == 0;
        const auto now = std::chrono::steady_clock::now();
        if (on) {
            if (!armed) {
                armed = true;
                armed_since = now;
                std::cout << "[ArtiH1] motor power on (" << v.status.motor_mv / 1000.0 << " V), waiting for the motors"
                          << std::endl;
            }
            if (!motor_io_->comm_fault()) {
                safety_powered_ = true;   // from here a power or link loss is an emergency stop
                std::cout << "[ArtiH1] motors answer: starting." << std::endl;
                return true;
            }
            if (now - armed_since > motor_timeout) {
                throw std::runtime_error("[ArtiH1] motor power is on but the motors did not answer within " +
                                         std::to_string(cfg.motor_power_timeout) + " s.");
            }
        } else if (armed) {
            armed = false;
            std::cout << "[ArtiH1] motor power lost before the start-up; re-arm again." << std::endl;
        }
        if (now - last_print >= kPrintPeriod) {
            last_print = now;
            safety_print_status("[ArtiH1] waiting for motor power:");
        }
        next += kPeriod;
        std::this_thread::sleep_until(next);
    }
    return false;
}

void robot::ArtiH1::safety_service_or_throw() {
    safety_service();
    if (safety_estop_) {
        throw std::runtime_error("[ArtiH1] emergency stop during the start-up (motor power or safety link lost). "
                                 "Restart the controller after the operator re-arms.");
    }
}

void robot::ArtiH1::safety_service() {
    if (!safety_link_) return;
    safety_link_->feed();   // main thread alive: the HOST_CMD counter may advance
    const int64_t now = safety::SafetyLink::now_ms();
    safety_view_ = safety_link_->view();
    safety_healthy_ = safety_link_->healthy(safety_view_);

    // HOST_CMD mode: autonomous while the I3 external command drives the robot (olaf_update_mode), else joystick
    const bool autonomous = autonomous_;
    // software e-stop = the fault hold (IMU / motor link / joystick): the robot is being stood up and held; the ESP32
    // opens the contactor if it does not report "stood" within its t_soft_ms
    const bool soft_estop = holding_ && !safety_estop_;
    safety_link_->set_host_state(autonomous ? MODE_AUTONOMOUS : MODE_JOYSTICK, !safety_estop_, soft_estop,
                                 soft_estop && safety_stood());

    // operator combos on the physical pad (a lost pad reads as released)
    joy_interface::joy_data_t joy{};
    const bool joy_ok = joy_io_ && joy_io_->connected();
    if (joy_ok) joy_io_->read(joy);
    const bool mode_buttons = joy.cross || joy.circle;
    const bool rearm_combo = joy_ok && joy.l1 && joy.r1 && joy.triangle && !joy.square && !mode_buttons;
    const bool cal_combo = joy_ok && joy.l1 && joy.r1 && joy.square && !joy.triangle && !mode_buttons;
    if (safety_rearm_combo_.update(rearm_combo, now)) {
        const char* why = nullptr;
        if (safety_link_->request_rearm(safety_estop_, &why)) {
            std::cout << "[ArtiH1] safety: re-arm requested" << std::endl;
        } else {
            std::cout << "[ArtiH1] safety: re-arm refused: " << (why ? why : "?") << std::endl;
        }
    }
    if (safety_tof_cal_combo_.update(cal_combo, now)) {
        if (!safety_powered_ || safety_estop_ || holding_ || olaf_walking_) {
            std::cout << "[ArtiH1] safety: ToF calibration refused: stand still on a clear floor after the start-up"
                      << std::endl;
        } else {
            safety_link_->request_tof_cal();
            std::cout << "[ArtiH1] safety: ToF floor calibration requested (keep the floor in front clear)" << std::endl;
        }
    }

    const safety::Reaction r = safety::react(safety_view_, safety_healthy_, olaf_walking_, autonomous);
    if (r.estop && safety_powered_ && !safety_estop_) safety_enter_estop(r.estop_reason);
    if (r.block_walk != safety_block_walk_) {
        std::cout << "[ArtiH1] safety: protective stop cause (ToF) " << (r.block_walk ? "present" : "cleared") << std::endl;
    }
    if (r.batt_low && !safety_batt_low_) {
        std::cerr << "[ArtiH1] safety WARNING: battery low (" << safety_view_.status.motor_mv / 1000.0 << " V)" << std::endl;
    }
    if (r.tof_uncal && !safety_tof_uncal_) {
        std::cout << "[ArtiH1] safety: ToF has no floor baseline; stand on a clear floor and hold L1 + R1 + square" << std::endl;
    }
    safety_protective_stop_ = r.protective_stop;
    safety_block_walk_ = r.block_walk;
    safety_batt_low_ = r.batt_low;
    safety_tof_uncal_ = r.tof_uncal;

    // print every ESP_STATUS change (no ROS 2 status topic in this controller yet; the CSV log has every row)
    const auto& s = safety_view_.status;
    const auto& p = safety_last_printed_;
    if (safety_view_.have_status && (!safety_status_printed_ || s.state != p.state || s.trip_reason != p.trip_reason ||
                                     s.faults != p.faults || s.stop_flags != p.stop_flags || s.coil != p.coil)) {
        safety_print_status("[ArtiH1] safety:");
        safety_last_printed_ = s;
        safety_status_printed_ = true;
    }
}

void robot::ArtiH1::safety_enter_estop(const char* reason) {
    safety_estop_ = true;
    if (olaf_servo_run_) {
        std::lock_guard<std::mutex> lock(olaf_servo_mutex_);   // no servo write can land after this
        olaf_servo_active_ = false;
    }
    olaf_stand_request_ = false;
    for (std::size_t i = 0; i < NUM_JOINTS; ++i) motor_command_[i] = motor_interface::motor_command_t{};
    if (motor_io_) motor_io_->write(motor_command_);
    const double t = log_start_ == std::chrono::steady_clock::time_point{} ? 0.0
                     : std::chrono::duration<double>(std::chrono::steady_clock::now() - log_start_).count();
    std::cerr << "[ArtiH1] t=" << t << " s EMERGENCY STOP: " << (reason ? reason : "safety link") << ". Motor power is"
              << " assumed off: policy stopped, zero motor commands, mode buttons ignored, no power request for the rest"
              << " of this run. Restart the controller after the operator re-arms." << std::endl;
    safety_print_status("[ArtiH1] safety:");
    if (log_file_ != nullptr) std::fflush(log_file_);
}

bool robot::ArtiH1::safety_stood() const {
    // stand reached during the fault hold: settle time over, motor link up and every joint at the hold target
    if (!holding_ || !motor_io_ || motor_io_->comm_fault()) return false;
    const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - hold_start_).count();
    if (t < fault_settle_time_) return false;
    const double tolerance = safety_link_ ? safety_link_->config().stood_joint_tolerance : 0.1;
    for (std::size_t i = 0; i < NUM_JOINTS; ++i) {
        const auto motor_index = joint_id_to_motor_index_.at(kinematics_->joint_id(kPolicyJointNames[i]));
        if (std::abs(last_motor_status_[motor_index].position - q_target_[i]) > tolerance) return false;
    }
    return true;
}

int robot::ArtiH1::safety_fault_bits() const {
    return (safety_estop_ ? FAULT_SAFETY_ESTOP : 0) | (safety_block_walk_ ? FAULT_SAFETY_PROTECTIVE : 0);
}

void robot::ArtiH1::safety_print_status(const char* prefix) const {
    const auto& v = safety_view_;
    if (!v.have_status) {
        std::printf("%s no ESP_STATUS yet (%s %s)\n", prefix, safety_link_ ? safety_link_->config().device.c_str() : "-",
                    v.port_open ? "open" : "not open");
        return;
    }
    const auto& s = v.status;
    char tof[48];
    if (s.tof_min_mm == safety::TOF_NONE_MM) {
        std::snprintf(tof, sizeof(tof), "none (age %u ms)", unsigned(s.tof_age_ms));
    } else {
        std::snprintf(tof, sizeof(tof), "%u mm (age %u ms)", unsigned(s.tof_min_mm), unsigned(s.tof_age_ms));
    }
    std::printf("%s link %s, state %s, trip %s, faults %s, stop %s, coil %u, motor %.2f V, ToF %s\n", prefix,
                safety_healthy_ ? "ok" : "LOST", safety::state_name(s.state), safety::trip_reason_name(s.trip_reason),
                safety::faults_string(s.faults).c_str(), safety::stop_flags_string(s.stop_flags).c_str(),
                unsigned(s.coil), s.motor_mv / 1000.0, tof);
    std::fflush(stdout);
}
