#ifndef ARTI_H1_ARTI_H1_HPP_
#define ARTI_H1_ARTI_H1_HPP_

// ARTI-H1 robot class. Sources by role (arti_h1/): arti_h1.cpp construction, observation.cpp state
// estimate and observation, mode.cpp state machine / I3 mode / stops / control step, servo.cpp action
// post-processing, safety.cpp ESP32 safety link, homing.cpp start-up and limp check, logging.cpp CSV logs and
// printouts. The pure Olaf numerics are in arti_h1/olaf_math.hpp (host parity test).

#include <array>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "policy/robot.hpp"
#include "policy/onnx_policy.hpp"
#include "arti_h1/olaf_inekf.hpp"
#include "arti_h1/olaf_math.hpp"
#include "hardware/imu/sensor_interface.hpp"
#include "hardware/safety/safety_link.hpp"

namespace robot {

class ArtiH1 : public Robot {
public:
    // config_file: robot yaml (robot_olaf.yaml). model_file: walking ONNX instead of the yaml model_file (parameter
    // model_file); empty = the yaml. Hardware from the caller (ROS 2 controller node: io over the hardware nodes'
    // topics, safety_io over the safety_link node). io.motors == nullptr = sensors only (parameter imu_test_only):
    // only the IMU test below can run. safety_io == nullptr = no safety link.
    ArtiH1(const std::string& config_file, const std::string& model_file, robot_io::RobotIO io,
           std::unique_ptr<safety::SafetyIO> safety_io);

    virtual ~ArtiH1();

    void initialize() override;

    void observation() override;

    void control() override;

    // Observation check (parameter observe): print every value of the last observation() in readable units (no
    // policy, the motors keep holding the default pose). Tilt / move the robot by hand and check the signs.
    void print_observation() const;

    // Append the last observation() to the runtime log (if the robot yaml log_file is set); used by observe.
    void log_observation();

    // IMU stabilisation before the policy starts (parameter imu_calibration on / off), overrides policy.imu_still_time:
    // on = gyro bias average over imu_still_time (10 s if the yaml has 0) + wait for the attitude to converge; off = skip.
    void set_imu_calibration(bool on) { imu_still_time_ = on ? (imu_still_time_ > 0.0 ? imu_still_time_ : 10.0) : 0.0; }
    double imu_still_time() const { return imu_still_time_; }
    // control period of the policy loop (policy.control_dt): the controller node runs observation() / control() at it
    double control_dt() const { return control_dt_; }
    // stop the olaf servo thread (it writes the motor commands); the controller node calls it before Robot::stop()
    void shutdown_servo();

    // Home-offset check (parameter no_torque): after homing (initialize()) every leg motor gets kp 0 (policy kd only,
    // so the legs are limp but damped). Put the robot on the jig. The jig holds the pose policy.jig_pose (not the joint
    // zero: -25 / +50 / +25 deg on hip_pitch / knee / ankle_pitch). update_limp_stats() averages each joint reading
    // every control step (~2 s window); print_limp_report() prints the reading, its error against the jig pose, the
    // left / right difference and, per motor, the homing_offset that would remove the error (offset - error).
    void set_no_torque();

    void update_limp_stats();

    void print_limp_report() const;

    // IMU test (parameter imu_test_only): reads every IMU listed under the robot yaml 'sensors' (imu_body and any extra one,
    // e.g. iAHRS). imu_test_step() logs all of them to <log_file>_imu_<stamp>.csv every call; print_imu_test() prints
    // one line per IMU (roll / pitch / yaw, gyro, accel, temperature) and marks the IMU that is rotating, so turning one
    // sensor by hand shows which name / index it is.
    void imu_test_step();

    void print_imu_test() const;

    // ESP32 safety link (hardware/safety, config/arti_h1/safety_link.yaml). The ESP32 boots with the motor
    // contactor open, so with a link configured the motors have no power until the operator re-arms:
    //   safety_start()          opens the link (HOST_HELLO 1 Hz, HOST_CMD 50 Hz); call after start()
    //   wait_for_motor_power()  feeds the heartbeat, reads the re-arm combo and returns once the ESP32 is ARMED and the
    //                           motors answer (false on keep_running() == false; throws if the link is incompatible)
    //   safety_sleep()          a sleep that keeps the heartbeat alive (use it instead of sleep_for in the main thread)
    //   safety_stop()           clears the power request (the ESP32 opens the contactor) and closes the port
    // From wait_for_motor_power() on, power off / link lost is a latched emergency stop for the rest of the run.
    // Without a link every call is a no-op and wait_for_motor_power() returns true at once.
    //
    // Stops (control(), safety_service()). Every stop is one of two kinds:
    //   protective stop: motor power stays on, the robot stands still, it ends by itself when the cause is gone (no
    //     task resumes). Causes: IMU lost (pose hold, see below), joystick lost (zero command, the STAND policy runs;
    //     pad input again only from neutral), ToF near / ToF fault / no ToF floor baseline (ESP32 stop flags).
    //   emergency stop: latched; the power request is cleared, so the ESP32 opens the contactor; zero motor commands.
    //     Causes: fall (tilt > max_tilt), motor link lost, safety link lost, motor power off. Ends only through the
    //     operator re-arm (then restart the controller). Without a safety link a fall or a motor link loss damps the
    //     joints and ends the controller instead (safe_stop).
    void safety_start();

    bool wait_for_motor_power(const std::function<bool()>& keep_running);

    void safety_sleep(std::chrono::milliseconds duration);

    void safety_stop();

    // ---------------------------------------------------------------------------------------------------------------
    // I3 (ROS 2 controller node): autonomous mode, olaf policies only. Off unless enable_autonomous_mode(true)
    // (parameter i3.enable); then nothing below changes the pad behaviour.
    //   START on the pad toggles joystick <-> autonomous mode, only in stand-neutral: STAND policy running, no switch
    //   pending, sticks released, no IMU hold and no emergency stop (else the press is refused with a message).
    //   In autonomous mode the external command (set_external_command, from the node's arbiter) replaces the pad's
    //   sticks and cross / circle; the safety reactions (protective stop, emergency stop) are the same.
    //   The physical pad always wins: any stick past pad_threshold or any button other than START, a lost pad, an IMU
    //   hold or an emergency stop returns to joystick mode at once (and a walking robot then stands at the next
    //   touchdown, as after circle).
    static constexpr uint8_t kPolicyWalk = 1;    // humanoid_interfaces JoyCommand REQUEST_WALK
    static constexpr uint8_t kPolicyStand = 2;   // REQUEST_STAND

    struct ExternalCommand {
        uint64_t revision{0};            // changes whenever the arbiter's target changes; a new revision is acted on
        uint8_t policy{kPolicyStand};    // target policy
        uint32_t command_seq{0};         // JoyCommand seq of the accepted command behind this target
        std::array<double, 3> walk{};    // vx m/s, vy m/s, wz rad/s (clipped to the training range here)
        std::array<double, 4> stand{};   // dz m, roll, pitch, yaw rad (clipped to the training range here)
    };

    struct Status {
        bool autonomous{false};
        uint8_t policy{kPolicyStand};    // running policy
        bool switching{false};           // STAND requested, waiting for the touchdown
        bool estop{false};               // latched emergency stop
        bool protective_stop{false};     // a protective-stop cause is present (ToF, IMU hold, joystick lost)
        bool fallen{false};              // the emergency stop came from a fall
        bool pose_settled{false};        // STAND: the trunk command reached its target
        std::array<double, 3> cmd{};     // walk command being executed (vx, vy, wz)
        std::array<double, 3> meas{};    // estimated pelvis velocity (x, y, pelvis frame) and yaw rate
        uint32_t policy_switches{0};     // counts finished WALK / STAND switches
        uint32_t switch_command_seq{0};  // command_seq behind the last finished switch (0 = pad)
    };

    void enable_autonomous_mode(bool on, double pad_threshold = 0.3);

    // Call once per control tick before observation().
    void set_external_command(const ExternalCommand& command) { external_ = command; }

    Status status() const;

private:

    bool autonomous_allowed_{false};
    bool autonomous_{false};
    double pad_threshold_{0.3};
    bool prev_start_{false};
    ExternalCommand external_;
    uint64_t external_revision_done_{0};
    uint32_t olaf_request_seq_{0};       // command_seq of the pending switch (0 = pad)
    uint32_t policy_switches_{0};
    uint32_t switch_command_seq_{0};
    std::array<double, 3> olaf_meas_{};
    // START / pad override / leaving autonomous mode; returns true while the external command drives the robot
    bool olaf_update_mode(const joy_interface::joy_data_t& joy, bool joy_ok);
    void home(uint8_t index);

    std::vector<pinocchio::JointIndex> joint_ids_;

    std::unordered_map<pinocchio::JointIndex, uint8_t> joint_id_to_motor_index_;

    uint8_t imu_sensor_index_{};

    pinocchio::FrameIndex imu_frame_id_{};

    Eigen::Vector3d imu_translation_{};

    Eigen::Quaterniond frame_q_imu_{
        Eigen::Quaterniond::Identity()
    };

    std::vector<pinocchio::FrameIndex> foot_frame_ids_;

    std::vector<Eigen::Vector3d> foot_toe_offsets_;

    // Policy settings from the robot yaml 'policy' / 'olaf' (must match the training env, ArtiH1OlafEnv).
    controller::OnnxPolicy* walk_policy_{nullptr};   // ONNX runner of the WALK policy (model_file)

    std::array<double, 12> default_pose_{};   // first reference frame, policy order

    std::size_t observation_size_{80};       // log width (olaf walk 80; standing pads one column)

    std::array<double, 12> policy_kp_{};      // motor.yaml kp / kd, driver units, motor index order

    std::array<double, 12> policy_kd_{};

    double control_dt_{1.0 / 60.0};

    double gait_phase_{0.0};                  // logged 'phase' column: olaf walk phase (0 while standing)

    double initial_gait_phase_{0.0};          // clock at the policy start (training standstill = reference frame 0)

    double max_tilt_{0.7};

    double imu_still_time_{0.0};              // s: hold the default pose still to average the gyro bias; 0 = off

    double imu_converge_tolerance_{0.5};      // deg: IMU roll / pitch vs accelerometer tilt before the policy starts

    double imu_converge_timeout_{180.0};      // s: start anyway (with a warning) after this long

    std::array<double, 3> imu_gyro_bias_{};   // rad/s, sensor frame; subtracted from the gyro in observation()

    double imu_attitude_gain_{0.0};           // 1/s: own gyro + accelerometer attitude filter; 0 = MTi orientation

    Eigen::Quaterniond attitude_q_{Eigen::Quaterniond::Identity()};   // sensor to world (own filter)

    bool attitude_initialized_{false};

    std::chrono::steady_clock::time_point attitude_time_{};

    std::array<double, 4> last_attitude_{};   // w, x, y, z: the orientation the observation used

    double imu_stale_time_{0.2};              // s: stop when the IMU gyro / accelerometer samples stop changing this long

    double imu_recover_time_{1.0};            // s: the IMU must be fresh this long before the IMU hold ends

    std::chrono::steady_clock::time_point imu_stale_seen_{};   // last control() that saw imu_stale_

    std::array<double, 6> imu_last_sample_{};

    std::chrono::steady_clock::time_point imu_sample_time_{};

    bool imu_stale_{false};                   // set in observation(), control() stops on it

    double true_tilt_cos_{1.0};               // z of the real pelvis z axis (max_tilt check)

    Eigen::Quaterniond update_attitude(const sensor_interface::imu_data_t& imu_data, const Eigen::Quaterniond& mti_q);

    double stick_deadzone_{0.0};                 // |stick| below it counts as 0, so a released stick means "stand"

    std::array<double, 3> command_{};           // last walk command (vx m/s, vy m/s, yaw rate rad/s)

    std::array<double, 12> previous_actions_{};

    std::array<double, 12> previous_actions2_{};   // a(t-1)

    std::array<double, 12> previous_actions3_{};   // a(t-2) (shifted with the history, not observed)

    std::array<double, 12> q_target_{};            // last joint target sent (rad, policy order)

    // Runtime log (robot yaml 'log_file', empty = off): one CSV row per control step with the observation, the ONNX
    // outputs, the motor states and the raw IMU, so a real run can be replayed / compared with the simulator.
    std::FILE* log_file_{nullptr};

    std::FILE* imu_test_log_{nullptr};
    std::chrono::steady_clock::time_point imu_test_start_{};
    std::vector<sensor_interface::imu_data_t> imu_test_data_;

    std::chrono::steady_clock::time_point log_start_{};

    motor_interface::motor_state_t last_motor_status_[12]{};

    bool no_torque_{false};

    std::array<double, 12> limp_mean_pos_{};   // policy order, EMA of the joint positions while the legs are limp
    std::array<double, 12> jig_pose_{};        // policy order, joint readings expected on the jig (policy.jig_pose)

    bool limp_stats_init_{false};

    std::array<double, 4> last_imu_orientation_{};   // w, x, y, z (sensor to world)

    std::array<double, 3> last_imu_angular_velocity_{};

    std::array<double, 3> last_imu_linear_acceleration_{};   // sensor frame, m/s^2 (gravity included)

    double last_imu_temperature_{0.0};

    void write_log_row();

    // open the runtime log (or the IMU test log) named by the robot yaml log_file and write its CSV header
    void open_logs(const std::string& config_file, bool sensors_only, bool model_override);

    // IMU hold (protective stop): an IMU stop (no new samples for imu_stale_time) stops the policy; every joint is
    // held by the policy kp / kd at the last joint target, which then moves to the default stance over
    // fault_settle_time (policy.fault_settle_time, s; 0 = freeze exactly where it was). Once the IMU has been fresh
    // for imu_recover_time (policy.imu_recover_time, s) the hold ends by itself: STAND policy, reset like a policy
    // switch (imu_hold_release). CSV column 'fault' logs the bits below.
    // 16 / 32: emergency stop (latched) / ToF protective stop cause present
    enum FaultBits : int { FAULT_IMU = 1, FAULT_MOTOR_COMM = 2, FAULT_JOY = 4, FAULT_HOLDING = 8,
                           FAULT_SAFETY_ESTOP = 16, FAULT_SAFETY_PROTECTIVE = 32 };
    int fault_status() const;
    void report_faults(int status);
    void hold_control();
    void imu_hold_release();
    int fault_{0};                                   // last fault_status() | FAULT_HOLDING while holding
    bool holding_{false};
    std::array<double, 12> hold_from_{};             // policy order: joint target when the hold started
    std::chrono::steady_clock::time_point hold_start_{};
    double fault_settle_time_{1.0};
    // Joystick lost (protective stop): the pad reads as released, so the policy runs on the zero command and stands.
    // When the pad is back its input counts only after the sticks are inside stick_deadzone and cross / circle /
    // START are released (11-13: the DualSense dropped every ~10 s over Bluetooth, so no pose hold here).
    bool joy_wait_neutral_{false};
    bool fallen_{false};

    // Emergency stop (fall, motor link lost): safety_enter_estop() with a safety link; without one safe_stop().
    void emergency_stop(const std::string& reason);

    // Damping only (kp 0) on every joint, then throw: an emergency stop without a safety link.
    [[noreturn]] void safe_stop(const std::string& reason);

    // ---------------------------------------------------------------------------------------------------------------
    // ESP32 safety link (see safety_start()). safety_service() runs once per main-thread tick (observation(), the
    // start-up loops): it feeds the heartbeat, sends the host state (mode, power request), reads the operator combos
    // and applies the ESP_STATUS reactions:
    //   power off / coil 0 / link lost (> status_timeout_ms) after motor power was confirmed -> latched emergency stop:
    //     the policy and the servo stop, every joint gets a zero command (kp 0, kd 0), the mode buttons are ignored and
    //     the power request stays off for the rest of the run (restart the controller after the operator re-arms)
    //   STOP_TOF_NEAR while walking (or STOP_TOF_FAULT in autonomous mode) -> protective stop: STAND at the next
    //     touchdown; WALK is refused while the cause is present. Ignored while standing.
    //   STOP_BATT_LOW -> warning only
    // Pad combos (F710: LB / RB = l1 / r1, Y = triangle, X = square), held rearm_hold_ms / tof_cal_hold_ms:
    //   L1 + R1 + triangle: re-arm request (rearm_seq + 1) if the link is healthy and the ESP32 reports no latched fault
    //   L1 + R1 + square  : ToF floor calibration (CMD_TOF_CAL), standing only
    std::unique_ptr<safety::SafetyIO> safety_link_;
    safety::LinkView safety_view_{};    // last view, taken in safety_service()
    bool safety_healthy_{false};
    safety::ComboHold safety_rearm_combo_;
    safety::ComboHold safety_tof_cal_combo_;
    bool safety_powered_{false};        // motor power confirmed (wait_for_motor_power): power loss = emergency stop
    bool safety_estop_{false};          // latched emergency stop
    bool safety_protective_stop_{false};
    bool safety_block_walk_{false};
    bool safety_batt_low_{false};
    bool safety_tof_uncal_{false};
    bool safety_status_printed_{false};
    esp_status_t safety_last_printed_{};
    void safety_service();
    void safety_service_or_throw();     // start-up loops: an emergency stop aborts the start-up
    void safety_enter_estop(const char* reason);
    void safety_print_status(const char* prefix) const;
    int safety_fault_bits() const;

    // ---------------------------------------------------------------------------------------------------------------
    // policy.observation: "olaf" (the only one) = arti_h1_olaf (arXiv 2512.16705) walking + standing policies, one ONNX
    // each (model_file = walking, olaf.stand_model_file = standing), switched with the pad (cross = walk, circle =
    // stand; the robot starts standing). Observation = ArtiH1OlafEnv._get_observations (policy order):
    //   pelvis position relative to the path frame (x, y, height) 3, pelvis orientation relative to the path frame
    //   (first two rotation-matrix columns, row-major) 6, pelvis linear velocity (pelvis frame) 3, gyro (pelvis frame) 3,
    //   joint pos - default 12, joint vel 12, a(t) 12, a(t-1) 12, motor temperatures (clip [70, 85] C, scaled to
    //   [-1, 1]) 12, then walking: gait phase (cos, sin) 2 + path velocity g (vx, vy, wz) 3 (80-D);
    //   standing: g = (dz, roll, pitch, yaw) of the trunk 4 (79-D).
    // The pelvis pose / velocity / orientation come from olaf_estimate(): the contact-aided invariant EKF (OlafInEKF, the
    // paper's [42]) on the MTi-3 gyro / accelerometer and the leg kinematics; the path frame / phase / g follow the env
    // (olaf_advance()). Runtime (paper Sec. VII-C): the policy runs at 50 Hz (policy.control_dt 0.02); its q_des is
    // upsampled with a first-order hold to olaf.actuator_rate (600 Hz), slew limited and low-pass filtered at
    // olaf.action_lowpass_hz (37.5 Hz) in the servo thread (olaf_servo_loop), which writes the motor commands.
    bool olaf_obs_{false};
    bool olaf_walking_{false};
    // WALK -> STAND (BD-X Sec. VIII-A): circle requests the switch; the WALK policy keeps stepping at zero velocity until
    // the next touchdown (estimator contact: both soles down now, not both in the previous step), at most
    // olaf.stand_switch_timeout s. Sim (scripts/eval_switch.py, 256 envs): 17.6 % switch falls vs 24.6 % immediate.
    bool olaf_stand_request_{false};
    bool olaf_both_down_prev_{true};
    double olaf_stand_request_time_{0.0};
    double olaf_stand_switch_timeout_{1.0};
    // policy switch = env reset (ArtiH1OlafEnv._reset_idx): a(t), a(t-1) = the measured pose as an action,
    // clamp((q - default) / scale, -1, 1), and the servo (q_des ramp, low-pass) restarts at q. Without it the STAND
    // policy saw the WALK's +-1 knee actions in its history and saturated (11-20 robot runs, both knees -1 -> fall).
    std::array<double, 12> olaf_action_scale_{0.3, 0.3, 0.3, 0.3, 0.7, 0.7, 0.8, 0.8, 0.6, 0.6, 0.35, 0.35};
    template <typename MotorStatus>
    void olaf_switch_reset(const MotorStatus& motor_status);
    std::unique_ptr<controller::OnnxPolicy> olaf_stand_controller_;
    double olaf_walk_period_{0.8};
    double olaf_walk_start_phase_{0.92};
    double olaf_path_max_distance_{0.10};
    double olaf_path_max_yaw_{0.35};
    double olaf_stand_path_tau_{0.5};
    std::array<double, 2> olaf_thermal_clip_{70.0, 85.0};
    std::array<std::array<double, 2>, 3> olaf_walk_range_{};     // vx, vy, wz (min, max): full stick
    std::array<std::array<double, 2>, 4> olaf_stand_range_{};    // dz, roll, pitch, yaw (min, max): full stick
    std::array<double, 4> olaf_stand_rate_{};                    // max g change per second (standing)
    std::vector<std::array<double, 3>> olaf_walk_keys_;          // reference clip keys (path velocity)
    int olaf_knn_{4};
    double olaf_contact_tolerance_{0.012};                       // m: a sole this close to the lowest sole is in contact
    // estimator (ArtiH1OlafEnv._estimate): the filter restarts from the MTi-3 attitude on the first olaf_restart_steps
    // estimates (the env: episode_length_buf <= 2), then propagates / corrects every control step
    OlafInEKF olaf_ekf_;
    int olaf_est_steps_{0};
    static constexpr int olaf_restart_steps_ = 3;
    bool olaf_est_init_{false};
    Eigen::Matrix3d olaf_R_{Eigen::Matrix3d::Identity()};       // estimated world_R_pelvis
    Eigen::Vector3d olaf_pos_{Eigen::Vector3d::Zero()};
    Eigen::Vector3d olaf_vel_{Eigen::Vector3d::Zero()};
    std::array<bool, 2> olaf_contact_{{true, true}};
    std::array<Eigen::Vector3d, 2> olaf_feet_world_{};
    std::array<double, 2> olaf_feet_yaw_{};
    double olaf_root_yaw_{0.0};
    std::array<double, 3> olaf_path_{};                          // x, y, psi
    double olaf_phase_{0.0};
    std::array<double, 4> olaf_g_{};
    std::array<double, 4> olaf_g_target_{};
    // STAND stick shaping (operator comfort; slower than the training follow, so still in distribution):
    // continuous deadzone, expo curve (olaf.stand_stick_expo, 0 = linear) and a first-order low-pass on the target
    // (olaf.stand_target_tau s, 0 = off) before the stand_command_rate limit
    double olaf_stand_stick_expo_{0.0};
    double olaf_stand_target_tau_{0.0};
    std::array<double, 4> olaf_g_target_filt_{};
    bool olaf_prev_cross_{false};
    bool olaf_prev_circle_{false};
    bool olaf_stand_switch_{false};
    std::array<double, 3> olaf_project_walk(const std::array<double, 3>& g) const;
    void olaf_estimate(const Eigen::Matrix3d& world_R_root, const Eigen::Vector3d& gyro_root,
                       const Eigen::Vector3d& accel_root, const Eigen::Vector3d& imu_root);
    void olaf_reset_path();
    void olaf_advance();
    // pad / I3 command of this tick: mode, WALK / STAND switching, control input g (observation())
    void olaf_update_command(const motor_interface::motor_state_t* motor_status);

    // servo thread (runtime chain): first-order hold from olaf_q_des_prev_ to olaf_q_des_ over the control period,
    // slew limit olaf_rate_limit_ (rad/s), low-pass alpha = 1 - exp(-2 pi f_c / actuator_rate); policy order.
    // Mirrors ArtiH1OlafEnv._apply_action (physics step = one servo tick).
    double olaf_actuator_rate_{600.0};
    double olaf_lowpass_hz_{37.5};          // WALK policy (training value)
    double olaf_stand_lowpass_hz_{-1.0};    // STAND policy; < 0 = same as olaf_lowpass_hz_
    bool olaf_servo_walking_{false};        // mode of the q_des in the servo (set with it, under the servo mutex)
    double olaf_rate_limit_{5.24};
    std::mutex olaf_servo_mutex_;
    std::thread olaf_servo_thread_;
    std::atomic<bool> olaf_servo_run_{false};       // thread alive
    std::atomic<bool> olaf_servo_active_{false};    // thread writes the motor commands (false while holding / stopped)
    std::array<double, 12> olaf_q_des_prev_{};
    std::array<double, 12> olaf_q_des_{};
    std::array<double, 12> olaf_q_filt_{};
    int olaf_servo_tick_{0};                        // servo ticks since the last q_des
    void olaf_servo_start();
    void olaf_servo_stop();
    void olaf_servo_loop();
    void olaf_servo_set(const std::array<double, 12>& q_des);
};

} // namespace robot

#endif // ARTI_H1_ARTI_H1_HPP_