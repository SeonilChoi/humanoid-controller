// Hip roll static compliance test (ARTI-H1 on the hip roll jig, ARTI-H2/etc/hiproll_test).
//
// The pelvis plate and the tested leg's 01_hip part are clamped to the 3030 jig; the hip roll motor then twists the
// closed path jig -> pelvis -> yaw motor -> hip rotation part -> roll output -> gearbox -> roll housing -> 01_hip part ->
// clamp -> jig. The encoder angle q_e, the reported joint torque tau and the roll housing rotation relative to the
// pelvis (rotation IMU on the roll housing vs the pelvis Xsens) give the compliance c = d(dq_e - dq_link) / d tau.
// Only the tested hip roll gets a test signal; every other joint holds its pose with the walking gains (motor.yaml).
//
//   ./example_hiproll_static <motor.yaml> <hiproll_static.yaml> <output_dir> --leg L|R
//   ./example_hiproll_static <motor.yaml> <hiproll_static.yaml> <output_dir> --leg L --dry-run [--fast] [--fault <name>@<t>]
//
// Phases (one set of files per phase, every stream on the host monotonic clock 't'):
//   move_to_hold, axiscal_pre (3.1: 10 s still, 0.15 rad sine at 0.2 Hz x 3, 10 s still), clamp_attach (operator,
//   motors holding), baseline_pre (3.2, 30 s), load_check (first run, |tau| <= first_check_max), load (3.3, full
//   sequence x repeats), baseline_post (3.4, 30 s), clamp_remove (operator), axiscal_post.
// Abort (guide section 4): the hip roll torque ramps to 0 (method A: tau_ff, method B: q_des -> q), then all joints
// go to damping and the program ends. Ctrl+C and 'q' at a prompt do the same.
// --dry-run: no motor / IMU is opened; a simulated rig (hiproll_static.hpp DryPlant) stands in, so the sequence,
// the logs and each abort condition (--fault) can be checked without power. Dry-run data are simulated, never
// measurements: the run directory and meta.json say so.
// Analysis: tools/hiproll_static/analyze_hiproll_static.py <run_dir>.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <poll.h>
#include <unistd.h>

#include <yaml-cpp/yaml.h>

#include "hiproll_static.hpp"
#include "motor/core/motor_interface.hpp"
#include "motor/motor_manager.hpp"
#include "sensor/core/imu.hpp"
#include "sensor/core/sensor_interface.hpp"
#include "sensor/sensor_manager.hpp"

#ifndef HIPROLL_GIT_HASH
#define HIPROLL_GIT_HASH "unknown"
#endif

namespace {

using namespace hiproll;
namespace fs = std::filesystem;
using SteadyClock = std::chrono::steady_clock;

volatile std::sig_atomic_t g_sigint = 0;
void on_sigint(int) { g_sigint = g_sigint + 1; }

constexpr double HW_MARGIN = 0.05;  // rad kept inside motor.yaml min/max (as example_sysid)

// Homing constants, as robot::ArtiH1::home / example_sysid.
constexpr auto HOMING_PERIOD = std::chrono::milliseconds(10);
constexpr auto HOMING_SETTLE_TIME = std::chrono::milliseconds(500);
constexpr auto HOMING_TIMEOUT = std::chrono::seconds(15);
constexpr int HOMING_STALL_COUNT = 10;
constexpr double HOMING_MAX_LEAD = 0.15;
constexpr double HOMING_VELOCITY_FILTER = 0.2;
constexpr double HOMING_ZERO_TOLERANCE = 0.03;
constexpr auto HOMING_ZERO_TIMEOUT = std::chrono::seconds(3);

struct MotorInfo {
    bool unitree{false};
    double gear_ratio{1.0};
    double min{0.0}, max{0.0};
    double kp_driver{0.0}, kd_driver{0.0};
    // driver units -> joint side (Unitree takes rotor-side gains, CubeMars MIT output-side gains)
    double to_joint() const { return unitree ? gear_ratio * gear_ratio : 1.0; }
};

std::array<MotorInfo, N> load_motor_info(const std::string& file) {
    std::array<MotorInfo, N> info{};
    std::array<bool, N> seen{};
    const YAML::Node root = YAML::LoadFile(file);
    for (const auto& m : root["masters"]) {
        const std::string type = m["type"].as<std::string>();
        for (const auto& motor : m["motors"]) {
            const int i = motor["id"].as<int>() - 1;
            if (i < 0 || i >= N) throw std::runtime_error("Motor id out of range in " + file);
            info[i].unitree = type == "unitree";
            info[i].gear_ratio = motor["gear_ratio"].as<double>();
            info[i].min = motor["min"].as<double>();
            info[i].max = motor["max"].as<double>();
            info[i].kp_driver = motor["kp"].as<double>();
            info[i].kd_driver = motor["kd"].as<double>();
            seen[i] = true;
        }
    }
    for (int i = 0; i < N; ++i) {
        if (!seen[i]) throw std::runtime_error(std::string("No motor for joint ") + kJointNames[i]);
    }
    return info;
}

std::array<double, N> read12(const YAML::Node& node, const char* key) {
    const auto v = node[key].as<std::vector<double>>();
    if (v.size() != static_cast<std::size_t>(N)) throw std::runtime_error(std::string("'") + key + "' needs 12 values.");
    std::array<double, N> a{};
    std::copy(v.begin(), v.end(), a.begin());
    return a;
}

struct Config {
    std::string config_file;
    std::string zero_mode{"homing"};
    int loop_period_us{2000};
    bool hold_current{false};
    std::array<double, N> hold_pose{};
    double move_speed{0.2};
    std::string sensor_config;
    int imu_ref_index{0};
    int imu_rot_index{1};
    std::string imu_rot_model;
    std::array<double, 4> ref_imu_mount_xyzw{0.0, 0.0, 0.0, 1.0};
    std::string urdf_file;
    std::string method{"A"};
    double kd_a{0.5};          // joint side, method A
    double handover{1.0};      // s
    double b_gain{0.05};       // rad/s per N*m, method B integrator
    double b_max_rate{0.1};    // rad/s
    double b_tau_filter{0.05}; // s
    double b_max_offset{0.4};  // rad, |q_des - hold| limit
    bool b_freeze_avg{true};
    SequenceCfg seq;
    double first_check_max{4.0};
    bool first_check{true};
    double still{10.0}, sine_amp{0.15}, sine_freq{0.2};
    int sine_cycles{3};
    double baseline{30.0};
    double ref_capture{0.5};   // s at the start of a phase that sets the pelvis / link reference
    AbortCfg abort;
    double damping_kd{1.0};    // joint side, final damping
    DryCfg dry;
};

Config load_config(const std::string& file, char leg) {
    const YAML::Node r = YAML::LoadFile(file);
    Config c;
    c.config_file = file;
    c.zero_mode = r["zero_mode"].as<std::string>("homing");
    c.loop_period_us = r["loop_period_us"].as<int>(2000);
    if (r["hold_pose"].IsScalar() && r["hold_pose"].as<std::string>() == "current") {
        c.hold_current = true;
    } else {
        c.hold_pose = read12(r, "hold_pose");
    }
    c.move_speed = r["move_speed"].as<double>(0.2);
    const YAML::Node imu = r["imu"];
    c.sensor_config = imu["sensor_config"].as<std::string>();
    c.imu_ref_index = imu["ref_index"].as<int>(0);
    c.imu_rot_index = imu["rot_index"][std::string(1, leg)].as<int>();
    c.imu_rot_model = imu["rot_model"].as<std::string>("");
    const auto m = imu["ref_mount_xyzw"].as<std::vector<double>>();
    if (m.size() != 4) throw std::runtime_error("imu.ref_mount_xyzw needs 4 values");
    std::copy(m.begin(), m.end(), c.ref_imu_mount_xyzw.begin());
    c.urdf_file = r["urdf_file"].as<std::string>();
    c.method = r["method"].as<std::string>("A");
    if (c.method != "A" && c.method != "B") throw std::runtime_error("method must be A or B");
    c.kd_a = r["method_a"]["kd"].as<double>(0.5);
    c.handover = r["method_a"]["handover_time"].as<double>(1.0);
    c.b_gain = r["method_b"]["torque_gain"].as<double>(0.05);
    c.b_max_rate = r["method_b"]["max_rate"].as<double>(0.1);
    c.b_tau_filter = r["method_b"]["torque_filter"].as<double>(0.05);
    c.b_max_offset = r["method_b"]["max_offset"].as<double>(0.4);
    c.b_freeze_avg = r["method_b"]["freeze_during_average"].as<bool>(true);
    const YAML::Node s = r["sequence"];
    c.seq.steps = s["steps"].as<std::vector<double>>();
    c.seq.ramp = s["ramp_time"].as<double>(0.5);
    c.seq.settle = s["settle_time"].as<double>(1.0);
    c.seq.average = s["average_time"].as<double>(2.0);
    c.seq.repeats = s["repeats"].as<int>(3);
    c.seq.rest = s["rest_time"].as<double>(10.0);
    c.first_check = s["first_check"].as<bool>(true);
    c.first_check_max = s["first_check_max"].as<double>(4.0);
    const YAML::Node a = r["axis_cal"];
    c.still = a["still_time"].as<double>(10.0);
    c.sine_amp = a["amplitude"].as<double>(0.15);
    c.sine_freq = a["frequency"].as<double>(0.2);
    c.sine_cycles = a["cycles"].as<int>(3);
    c.baseline = r["baseline_time"].as<double>(30.0);
    c.ref_capture = r["reference_capture_time"].as<double>(0.5);
    const YAML::Node ab = r["abort"];
    c.abort.torque = ab["torque"].as<double>(11.0);
    c.abort.velocity = ab["velocity"].as<double>(0.5);
    c.abort.link_rotation_deg = ab["link_rotation_deg"].as<double>(2.0);
    c.abort.pelvis_tilt_deg = ab["pelvis_tilt_deg"].as<double>(1.0);
    c.abort.temperature = ab["temperature"].as<double>(60.0);
    c.abort.other_torque_fraction = ab["other_torque_fraction"].as<double>(0.8);
    c.abort.rated_torque = read12(ab, "rated_torque");
    c.abort.comm_timeout = ab["comm_timeout"].as<double>(0.05);
    c.abort.motor_stale_check = ab["motor_stale_check"].as<bool>(true);
    c.abort.motor_stale_time = ab["motor_stale_time"].as<double>(0.5);
    c.abort.tracking_error = ab["tracking_error"].as<double>(0.3);
    c.abort.ramp_down = ab["ramp_down_time"].as<double>(0.5);
    c.damping_kd = ab["damping_kd"].as<double>(1.0);
    if (const YAML::Node d = r["dry_run"]) {
        c.dry.compliance = d["compliance"].as<double>(c.dry.compliance);
        c.dry.backlash = d["backlash"].as<double>(c.dry.backlash);
        c.dry.jig_compliance = d["jig_compliance"].as<double>(c.dry.jig_compliance);
        c.dry.rot_imu_rate = d["rot_imu_rate"].as<double>(c.dry.rot_imu_rate);
        c.dry.rot_imu_delay = d["rot_imu_delay"].as<double>(c.dry.rot_imu_delay);
    }
    const double max_step = Sequence(c.seq, 1).max_abs_target();
    if (max_step >= c.abort.torque) throw std::runtime_error("sequence reaches the abort torque");
    return c;
}

// ---------------------------------------------------------------------------------------------------------------
// Back ends: the real rig (MotorManager + SensorManager) or the dry-run plant. Commands / states are joint side.
class Backend {
public:
    virtual ~Backend() = default;
    virtual void write(const std::array<Command, N>& cmd) = 0;
    virtual void read(std::array<MotorState, N>& st) = 0;
    virtual void read_imu(bool rot, ImuSample& s) = 0;
    virtual bool comm_fault() = 0;
    virtual void advance(double /*t*/, double /*dt*/) {}
    virtual void set_clamped(bool /*clamped*/) {}
    virtual void damp(double kd_joint) = 0;
};

class RealBackend : public Backend {
public:
    RealBackend(const std::string& motor_config, const Config& cfg, const std::array<MotorInfo, N>& info)
    : info_(info), motors_(motor_config), sensors_(cfg.sensor_config), ref_(cfg.imu_ref_index), rot_(cfg.imu_rot_index) {
        if (!sensors_.is<sensor_interface::Imu>(static_cast<uint8_t>(ref_))) throw std::runtime_error("imu.ref_index is not an IMU");
        if (!sensors_.is<sensor_interface::Imu>(static_cast<uint8_t>(rot_))) throw std::runtime_error("imu.rot_index is not an IMU");
    }

    void start() {
        sensors_.start();
        motors_.start();
    }

    void stop() {
        motors_.stop();
        sensors_.stop();
    }

    motor_manager::MotorManager& manager() { return motors_; }

    void write(const std::array<Command, N>& cmd) override {
        motor_interface::motor_command_t m[N]{};
        for (int i = 0; i < N; ++i) {
            m[i].position = cmd[i].position;
            m[i].velocity = cmd[i].velocity;
            m[i].torque = cmd[i].torque;  // joint side; the drivers convert (Unitree: / gear ratio)
            m[i].kp = cmd[i].kp / info_[i].to_joint();
            m[i].kd = cmd[i].kd / info_[i].to_joint();
        }
        motors_.write(m);
    }

    void read(std::array<MotorState, N>& st) override {
        motor_interface::motor_state_t s[N]{};
        motors_.read(s);
        for (int i = 0; i < N; ++i) st[i] = {s[i].position, s[i].velocity, s[i].torque, s[i].temperature, s[i].error};
    }

    void read_imu(bool rot, ImuSample& out) override {
        sensor_interface::imu_data_t d{};
        sensors_.sensor<sensor_interface::Imu>(static_cast<uint8_t>(rot ? rot_ : ref_)).read(d);
        out.q = {d.orientation[0], d.orientation[1], d.orientation[2], d.orientation[3]};
        out.gyro = {d.angular_velocity[0], d.angular_velocity[1], d.angular_velocity[2]};
        out.acc = {d.linear_acceleration[0], d.linear_acceleration[1], d.linear_acceleration[2]};
        out.temperature = d.temperature;
    }

    bool comm_fault() override { return !motors_.is_running() || motors_.comm_fault(); }

    void damp(double kd_joint) override {
        motor_interface::motor_command_t m[N]{};
        for (int i = 0; i < N; ++i) m[i].kd = kd_joint / info_[i].to_joint();
        motors_.write(m);
    }

private:
    const std::array<MotorInfo, N>& info_;
    motor_manager::MotorManager motors_;
    sensor_manager::SensorManager sensors_;
    int ref_, rot_;
};

class DryBackend : public Backend {
public:
    DryBackend(const DryCfg& cfg, int hip, const Vec3& axis) : plant_(cfg, hip, axis) {}
    void write(const std::array<Command, N>& cmd) override { cmd_ = cmd; }
    void read(std::array<MotorState, N>& st) override { st = plant_.state(); }
    void read_imu(bool rot, ImuSample& s) override { s = rot ? plant_.rot() : plant_.ref(); }
    bool comm_fault() override { return false; }
    void advance(double t, double dt) override { plant_.step(t, dt, cmd_); }
    void set_clamped(bool clamped) override { plant_.set_clamped(clamped); }
    void damp(double kd_joint) override {
        for (auto& c : cmd_) c = Command{0.0, 0.0, 0.0, 0.0, kd_joint};
    }

private:
    DryPlant plant_;
    std::array<Command, N> cmd_{};
};

// Homing, copied from example_sysid (= robot::ArtiH1::home).
void home(motor_manager::MotorManager& manager, motor_interface::motor_command_t* command, uint8_t index) {
    const auto& homing = manager.homing(index);
    const double dt = std::chrono::duration<double>(HOMING_PERIOD).count();
    motor_interface::motor_state_t status[N]{};
    manager.read(status);
    double target = status[index].position;
    command[index].position = target;
    command[index].kp = homing.kp;
    command[index].kd = homing.kd;
    manager.write(command);
    double velocity = 0.0;
    int stall_count = 0;
    const auto start = SteadyClock::now();
    auto next = start;
    while (stall_count < HOMING_STALL_COUNT) {
        next += HOMING_PERIOD;
        std::this_thread::sleep_until(next);
        if (g_sigint) throw std::runtime_error("Ctrl+C during homing.");
        if (!manager.is_running()) throw std::runtime_error("Motor communication stopped during homing.");
        const auto elapsed = SteadyClock::now() - start;
        if (elapsed > HOMING_TIMEOUT) {
            command[index] = motor_interface::motor_command_t{};
            manager.write(command);
            throw std::runtime_error("Homing timeout on " + std::string(kJointNames[index]));
        }
        manager.read(status);
        const double position = status[index].position;
        target += homing.direction * homing.velocity * dt;
        if (homing.direction * (target - position) > HOMING_MAX_LEAD) target = position + homing.direction * HOMING_MAX_LEAD;
        command[index].position = target;
        manager.write(command);
        velocity += HOMING_VELOCITY_FILTER * (status[index].velocity - velocity);
        const double torque = status[index].torque * homing.direction;
        if (elapsed > HOMING_SETTLE_TIME && torque >= homing.torque_threshold && std::abs(velocity) <= homing.velocity_threshold) {
            ++stall_count;
        } else {
            stall_count = 0;
        }
    }
    command[index] = motor_interface::motor_command_t{};
    command[index].kd = homing.hold_kd;
    manager.write(command);
    manager.set_homing_offset(index);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    manager.read(status);
    target = status[index].position;
    command[index].position = target;
    command[index].kp = homing.zero_kp;
    command[index].kd = homing.zero_kd;
    manager.write(command);
    const double step = homing.velocity * dt;
    next = SteadyClock::now();
    while (target != 0.0) {
        next += HOMING_PERIOD;
        std::this_thread::sleep_until(next);
        if (!manager.is_running()) throw std::runtime_error("Motor communication stopped during homing.");
        target = std::abs(target) <= step ? 0.0 : target - std::copysign(step, target);
        command[index].position = target;
        manager.write(command);
    }
    const auto zero_start = SteadyClock::now();
    while (true) {
        std::this_thread::sleep_for(HOMING_PERIOD);
        manager.read(status);
        if (std::abs(status[index].position) <= HOMING_ZERO_TOLERANCE) break;
        if (SteadyClock::now() - zero_start > HOMING_ZERO_TIMEOUT) {
            command[index] = motor_interface::motor_command_t{};
            manager.write(command);
            throw std::runtime_error(std::string(kJointNames[index]) + " did not reach zero after homing.");
        }
    }
    command[index].position = 0.0;
    command[index].kp = homing.hold_kp;
    command[index].kd = homing.hold_kd;
    manager.write(command);
    std::cout << "[hiproll] " << kJointNames[index] << " homed." << std::endl;
}

// Non-blocking line input from the terminal (the control loop keeps running while the operator works).
class LineReader {
public:
    // true and the line (without newline) when a full line is available
    bool poll_line(std::string& line) {
        pollfd p{STDIN_FILENO, POLLIN, 0};
        while (::poll(&p, 1, 0) > 0 && (p.revents & POLLIN)) {
            char buf[256];
            const ssize_t n = ::read(STDIN_FILENO, buf, sizeof(buf));
            if (n <= 0) break;
            buf_.append(buf, static_cast<std::size_t>(n));
        }
        const auto k = buf_.find('\n');
        if (k == std::string::npos) return false;
        line = buf_.substr(0, k);
        buf_.erase(0, k + 1);
        return true;
    }
    void clear() {
        std::string l;
        while (poll_line(l)) {}
        buf_.clear();
    }

private:
    std::string buf_;
};

std::string now_stamp(const char* fmt) {
    const std::time_t t = std::time(nullptr);
    char b[64];
    std::strftime(b, sizeof(b), fmt, std::localtime(&t));
    return b;
}

std::string json_str(const std::string& s) {
    std::string o = "\"";
    for (const char ch : s) {
        if (ch == '"' || ch == '\\') o += '\\';
        if (ch == '\n') {
            o += "\\n";
            continue;
        }
        o += ch;
    }
    return o + "\"";
}

template <typename T>
std::string json_arr(const T& a) {
    std::ostringstream o;
    o.precision(10);
    o << "[";
    for (std::size_t i = 0; i < a.size(); ++i) o << (i ? ", " : "") << a[i];
    return o.str() + "]";
}

// ---------------------------------------------------------------------------------------------------------------
// Hip roll command of one tick.
struct HipCmd {
    double q_des{0.0}, tau_ff{0.0}, kp{0.0}, kd{0.0};  // joint side
    bool position_mode{true};
    const char* seg{"hold"};
    int rep{0}, step{-1};
    double target{0.0};  // N*m, the load target (method A = tau_ff, method B = the torque the q_des loop aims at)
};

enum class End { Done, Abort, Stop };

using Profile = std::function<HipCmd(double tp, double dt, const std::array<MotorState, N>& st)>;

struct PhaseOpts {
    double duration{-1.0};          // s; < 0 = until the operator presses Enter
    std::string prompt;             // printed at the start if duration < 0 (or with the duration as a heads-up)
    bool capture_pelvis_ref{false}; // reference for the pelvis tilt check from the first ref_capture s
    bool capture_link_ref{false};   // reference for the link rotation check from the first ref_capture s
    bool link_check{false};         // link rotation check active (clamped phases)
    bool print_holds{false};        // print a line per averaging window
    bool clamped_after{false};      // dry run: the clamp is on after this phase
    bool unclamped_after{false};
};

class Test {
public:
    Test(const Config& cfg, const std::array<MotorInfo, N>& info, Backend& be, char leg, bool dry, bool fast, const fs::path& dir,
         const std::string& stem)
    : cfg_(cfg), info_(info), be_(be), leg_(leg), dry_(dry), fast_(fast), dir_(dir), stem_(stem) {
        hip_ = leg == 'L' ? 2 : 3;
        dt_ = cfg.loop_period_us * 1e-6;
        for (int i = 0; i < N; ++i) {
            kp_w_[i] = info[i].kp_driver * info[i].to_joint();
            kd_w_[i] = info[i].kd_driver * info[i].to_joint();
            lo_[i] = info[i].min + HW_MARGIN;
            hi_[i] = info[i].max - HW_MARGIN;
        }
        events_ = std::fopen((dir_ / (stem_ + "_events.csv")).c_str(), "w");
        if (events_ == nullptr) throw std::runtime_error("cannot open the events file");
        std::fprintf(events_, "t,phase,event,leg,rep,step,target_tau,note\n");
        t0_ = SteadyClock::now();
    }

    ~Test() {
        if (events_ != nullptr) std::fclose(events_);
    }

    int hip() const { return hip_; }
    double kp_walk(int i) const { return kp_w_[i]; }
    double kd_walk(int i) const { return kd_w_[i]; }
    std::array<double, N>& hold() { return hold_; }
    const std::array<MotorState, N>& state() const { return st_; }
    double now() const { return fast_ ? sim_t_ : std::chrono::duration<double>(SteadyClock::now() - t0_).count(); }
    int overruns() const { return overruns_; }
    const std::string& abort_reason() const { return abort_reason_; }
    const std::vector<std::string>& phase_log() const { return phase_log_; }
    LineReader& input() { return input_; }

    void event(const std::string& phase, const std::string& ev, int rep, int step, double target, const std::string& note) {
        std::fprintf(events_, "%.6f,%s,%s,%c,%d,%d,%.3f,%s\n", now(), phase.c_str(), ev.c_str(), leg_, rep, step, target, note.c_str());
        std::fflush(events_);
    }

    void refresh_state() {
        be_.advance(now(), dt_);
        be_.read(st_);
    }

    // Position-hold every joint at hold_ (walking gains), hip roll from 'hip'.
    std::array<Command, N> commands(const HipCmd& hip) const {
        std::array<Command, N> c{};
        for (int i = 0; i < N; ++i) c[i] = {std::clamp(hold_[i], lo_[i], hi_[i]), 0.0, 0.0, kp_w_[i], kd_w_[i]};
        c[hip_] = {std::clamp(hip.q_des, lo_[hip_], hi_[hip_]), 0.0, hip.tau_ff, hip.kp, hip.kd};
        return c;
    }

    End run_phase(const std::string& name, const PhaseOpts& opt, const Profile& profile) {
        phase_ = name;
        const std::string base = (dir_ / (stem_ + "_" + name)).string();
        std::FILE* fm = open_csv(base + "_motors.csv", motor_header());
        std::FILE* fr = open_csv(base + "_imu_ref.csv", imu_header());
        std::FILE* fo = open_csv(base + "_imu_rot.csv", imu_header());
        const double tp0 = now();
        event(name, "phase_start", 0, -1, 0.0, opt.prompt.empty() ? "" : "prompt");
        std::cout << "\n[hiproll] === " << name << (opt.duration >= 0 ? " (" + std::to_string(opt.duration) + " s)" : std::string(""))
                  << " ===" << std::endl;
        if (!opt.prompt.empty()) {
            std::cout << "[hiproll] " << opt.prompt << (opt.duration < 0 ? "  [Enter = continue, q + Enter = stop]" : "") << std::endl;
            input_.clear();
        }
        rot_intervals_.clear();
        QuatMean pelvis_acc, link_acc;
        if (opt.capture_pelvis_ref) pelvis_ref_valid_ = false;
        if (opt.capture_link_ref) link_ref_valid_ = false;
        if (!opt.link_check) link_ref_valid_ = false;
        std::string last_seg_key;
        HoldAcc acc;
        HipCmd hip;
        End end = End::Done;
        auto next = SteadyClock::now();
        while (true) {
            const double t = now();
            const double tp = t - tp0;
            if (opt.duration >= 0.0 && tp >= opt.duration) break;
            if (g_sigint) {
                end = End::Stop;
                event(name, "operator_stop", hip.rep, hip.step, hip.target, "Ctrl+C");
                break;
            }
            if (opt.duration < 0.0) {
                std::string line;
                const bool auto_ok = dry_ && tp >= 1.0;  // dry run answers prompts itself after 1 s
                if (auto_ok || input_.poll_line(line)) {
                    if (!auto_ok && line == "q") {
                        end = End::Stop;
                        event(name, "operator_stop", hip.rep, hip.step, hip.target, "q at prompt");
                    } else {
                        event(name, "operator_continue", hip.rep, hip.step, hip.target, dry_ ? "dry run auto" : "");
                    }
                    break;
                }
            }
            hip = profile(tp, dt_, st_);
            be_.write(commands(hip));
            if (fast_) sim_t_ += dt_;
            refresh_state();
            const double tn = now();
            sample_imus(tn, fr, fo);
            // references
            const Quat q_rel = qmul(qconj(ref_.q), rot_.q);
            if (opt.capture_pelvis_ref && tp < cfg_.ref_capture) {
                pelvis_acc.add(ref_.q);
                pelvis_ref_ = pelvis_acc.mean();
            } else if (opt.capture_pelvis_ref && !pelvis_ref_valid_ && pelvis_acc.count > 0) {
                pelvis_ref_valid_ = true;
                event(name, "pelvis_reference", 0, -1, 0.0, std::to_string(pelvis_acc.count) + " samples");
            }
            if (opt.capture_link_ref && tp < cfg_.ref_capture) {
                link_acc.add(q_rel);
                link_ref_ = link_acc.mean();
            } else if (opt.capture_link_ref && !link_ref_valid_ && link_acc.count > 0) {
                link_ref_valid_ = true;
                event(name, "link_reference", 0, -1, 0.0, std::to_string(link_acc.count) + " samples");
            }
            CheckInput in;
            in.hip = hip_;
            for (int i = 0; i < N; ++i) {
                in.q[i] = st_[i].position;
                in.dq[i] = st_[i].velocity;
                in.tau[i] = st_[i].torque;
                in.temp[i] = st_[i].temperature;
                in.error[i] = st_[i].error;
                in.q_des[i] = i == hip_ ? hip.q_des : hold_[i];
                in.position_mode[i] = i != hip_ || (hip.position_mode && hip.kp > 0.5 * kp_w_[hip_]);
                in.pos_min[i] = info_[i].min - HW_MARGIN;
                in.pos_max[i] = info_[i].max + HW_MARGIN;
            }
            in.motor_comm_fault = be_.comm_fault();
            if (cfg_.abort.motor_stale_check) {
                for (int i = 0; i < N; ++i) {
                    const double v[3] = {st_[i].position, st_[i].velocity, st_[i].torque};
                    motor_fresh_[i].update(v, 3, tn);
                    if (motor_fresh_[i].stale(tn, cfg_.abort.motor_stale_time)) in.motor_stale = kJointNames[i];
                }
            }
            if (ref_fresh_.stale(tn, cfg_.abort.comm_timeout)) in.imu_stale = "reference IMU (index " + std::to_string(cfg_.imu_ref_index) + ")";
            if (rot_fresh_.stale(tn, cfg_.abort.comm_timeout)) in.imu_stale = "rotation IMU (index " + std::to_string(cfg_.imu_rot_index) + ")";
            in.link_valid = opt.link_check && link_ref_valid_;
            in.link_rotation = qangle(qmul(q_rel, qconj(link_ref_)));
            in.pelvis_valid = pelvis_ref_valid_;
            in.pelvis_tilt = tilt_change(ref_.q, pelvis_ref_);
            write_motor_row(fm, tn, hip, in);
            // event per segment change, print per averaging window
            const std::string key = std::string(hip.seg) + "/" + std::to_string(hip.rep) + "/" + std::to_string(hip.step);
            if (key != last_seg_key) {
                if (opt.print_holds && acc.n > 0) finish_hold(acc, last_seg_key, name);
                acc = HoldAcc{};
                event(name, std::string("seg_") + hip.seg, hip.rep, hip.step, hip.target, "");
                last_seg_key = key;
            }
            if (std::string(hip.seg) == "avg") acc.add(hip, st_[hip_], in.link_rotation);
            const std::string why = check(cfg_.abort, in);
            if (!why.empty()) {
                abort_reason_ = why;
                std::cerr << "\n[hiproll] ABORT (" << name << ", t=" << tn << " s): " << why << std::endl;
                event(name, "abort", hip.rep, hip.step, hip.target, why);
                end = End::Abort;
                break;
            }
            if (!fast_) {
                next += std::chrono::microseconds(cfg_.loop_period_us);
                const auto n = SteadyClock::now();
                if (next < n) {
                    ++overruns_;
                    next = n;
                } else {
                    std::this_thread::sleep_until(next);
                }
            }
        }
        if (opt.print_holds && acc.n > 0) finish_hold(acc, last_seg_key, name);
        report_rot_imu(name);
        if (end != End::Done) ramp_down(hip, fm, fr, fo);
        if (end == End::Done && opt.clamped_after) {
            be_.set_clamped(true);
            event(name, "clamp_attached", 0, -1, 0.0, "operator");
        }
        if (end == End::Done && opt.unclamped_after) {
            be_.set_clamped(false);
            event(name, "clamp_removed", 0, -1, 0.0, "operator");
        }
        event(name, "phase_end", hip.rep, hip.step, hip.target, end == End::Done ? "done" : (end == End::Abort ? "abort" : "stop"));
        phase_log_.push_back(name + ":" + (end == End::Done ? "done" : (end == End::Abort ? "abort" : "stop")));
        std::fclose(fm);
        std::fclose(fr);
        std::fclose(fo);
        last_hip_ = hip;
        return end;
    }

    const HipCmd& last_hip() const { return last_hip_; }

    // Verdict on the +-first_check_max check run (printed before the operator confirms the full sequence).
    // Method A: does the motor apply tau_ff (reported tau follows tau_ff, q_e moves with it) and how far does the reported
    // torque overshoot tau_ff (the abort limit must clear max_step x that ratio).
    std::string check_run_report(const std::string& method, double max_step, double abort_torque) const {
        std::vector<const HoldRecord*> z, loaded;
        for (const auto& h : holds_) {
            if (h.phase != "load_check") continue;
            (std::abs(h.tau_ff) < 1e-9 && std::abs(h.target) < 1e-9 ? z : loaded).push_back(&h);
        }
        std::ostringstream o;
        o.setf(std::ios::fixed);
        o.precision(3);
        if (loaded.empty() || z.empty()) return "[hiproll] check run: no completed holds to judge.";
        double q0 = 0.0;
        for (const auto* h : z) q0 += h->q;
        q0 /= static_cast<double>(z.size());
        double sx = 0, sy = 0, sxx = 0, sxy = 0, rmin = 1e9, rmax = -1e9, rsum = 0;
        const double n = static_cast<double>(loaded.size());
        for (const auto* h : loaded) {
            const double x = method == "A" ? h->tau_ff : h->target, y = h->q - q0;
            sx += x; sy += y; sxx += x * x; sxy += x * y;
            const double r = h->tau / x;
            rmin = std::min(rmin, r);
            rmax = std::max(rmax, r);
            rsum += r;
        }
        const double slope = (n * sxy - sx * sy) / std::max(1e-12, n * sxx - sx * sx);
        const double ratio_mean = rsum / n;
        o << "[hiproll] check run: reported tau / " << (method == "A" ? "tau_ff" : "target") << " mean " << ratio_mean << " (min "
          << rmin << ", max " << rmax << "), dq_e / d" << (method == "A" ? "tau_ff " : "target ") << 1e3 * slope << " mrad/(N*m).";
        if (method == "A" && (ratio_mean < 0.3 || std::abs(slope) < 1e-3)) {
            o << "\n[hiproll] !!! tau_ff looks IGNORED (reported torque ~0 or q_e not moving): press q, set 'method: B' and run again.";
        } else if (method == "A" && ratio_mean < 0.9) {
            o << "\n[hiproll] !!! reported torque is well below tau_ff: check before continuing (q to stop).";
        }
        const double projected = max_step * std::max(1.0, rmax);
        if (rmax > 1.05) {
            o << "\n[hiproll] !!! reported torque exceeds the command by up to " << 100.0 * (rmax - 1.0) << " %: at the "
              << max_step << " N*m step it would read ~" << projected << " N*m (abort at " << abort_torque
              << "). Press q and raise abort.torque to 12 or lower the largest step to 9 N*m in the yaml.";
        } else {
            o << " Projected reported torque at the " << max_step << " N*m step: " << projected << " N*m (abort at " << abort_torque << ").";
        }
        return o.str();
    }

private:
    struct HoldRecord {
        std::string phase;
        double target{0}, tau_ff{0}, tau{0}, q{0};
    };

    void report_rot_imu(const std::string& phase) {
        if (rot_intervals_.empty()) return;
        std::vector<double> v = rot_intervals_;
        std::sort(v.begin(), v.end());
        const double med = v[v.size() / 2], mx = v.back();
        char b[256];
        std::snprintf(b, sizeof(b), "%zu samples, median interval %.1f ms, max %.1f ms (IMU timeout %.0f ms)", v.size() + 1, 1e3 * med,
                      1e3 * mx, 1e3 * cfg_.abort.comm_timeout);
        std::cout << "[hiproll] rotation IMU in " << phase << ": " << b << std::endl;
        if (mx > 0.5 * cfg_.abort.comm_timeout) {
            std::cout << "[hiproll] WARNING: rotation IMU gaps reach " << 1e3 * mx << " ms, close to the IMU timeout." << std::endl;
        }
        event(phase, "rot_imu_rate", 0, -1, 0.0, b);
    }

    struct HoldAcc {
        int n{0};
        double tau{0}, tau_ff{0}, q{0}, q_des{0}, link{0}, target{0};
        void add(const HipCmd& h, const MotorState& s, double link_rot) {
            ++n;
            tau += s.torque;
            tau_ff += h.tau_ff;
            q += s.position;
            q_des += h.q_des;
            link = std::max(link, link_rot);
            target = h.target;
        }
        void print(int, const std::string& key) const {
            std::printf("[hiproll]   %-12s target %+6.2f  tau_ff %+6.2f  tau %+6.2f N*m  q_e %+8.4f  q_des %+8.4f rad  max|link| %.3f deg\n",
                        key.c_str(), target, tau_ff / n, tau / n, q / n, q_des / n, link / DEG);
            std::fflush(stdout);
        }
    };

    void finish_hold(const HoldAcc& acc, const std::string& key, const std::string& phase) {
        acc.print(hip_, key);
        holds_.push_back({phase, acc.target, acc.tau_ff / acc.n, acc.tau / acc.n, acc.q / acc.n});
    }

    std::vector<HoldRecord> holds_;
    std::vector<double> rot_intervals_;
    double last_rot_sample_{-1.0};

    std::FILE* open_csv(const std::string& path, const std::string& header) {
        std::FILE* f = std::fopen(path.c_str(), "w");
        if (f == nullptr) throw std::runtime_error("cannot open " + path);
        std::setvbuf(f, nullptr, _IOFBF, 1 << 20);
        std::fprintf(f, "%s\n", header.c_str());
        return f;
    }

    static std::string motor_header() {
        std::string h = "t,seg,rep,step,target_tau";
        for (const char* j : kJointNames) {
            const std::string s(j);
            h += "," + s + "_qdes," + s + "_tauff," + s + "_kp," + s + "_kd," + s + "_q," + s + "_dq," + s + "_tau," + s + "_temp," + s + "_err";
        }
        return h + ",link_rot_deg,pelvis_tilt_deg,link_check,pelvis_check";
    }

    static std::string imu_header() { return "t,qw,qx,qy,qz,gx,gy,gz,ax,ay,az,temp"; }

    void write_motor_row(std::FILE* f, double t, const HipCmd& hip, const CheckInput& in) {
        std::fprintf(f, "%.6f,%s,%d,%d,%.4f", t, hip.seg, hip.rep, hip.step, hip.target);
        const auto cmd = commands(hip);
        for (int i = 0; i < N; ++i) {
            std::fprintf(f, ",%.6f,%.4f,%.3f,%.4f,%.6f,%.5f,%.4f,%.0f,%d", cmd[i].position, cmd[i].torque, cmd[i].kp, cmd[i].kd,
                         st_[i].position, st_[i].velocity, st_[i].torque, st_[i].temperature, static_cast<int>(st_[i].error));
        }
        std::fprintf(f, ",%.5f,%.5f,%d,%d\n", in.link_rotation / DEG, in.pelvis_tilt / DEG, in.link_valid ? 1 : 0, in.pelvis_valid ? 1 : 0);
    }

    void sample_imus(double t, std::FILE* fr, std::FILE* fo) {
        for (const bool rot : {false, true}) {
            ImuSample s;
            be_.read_imu(rot, s);
            const double v[7] = {s.q[0], s.q[1], s.q[2], s.q[3], s.gyro[0], s.gyro[1], s.gyro[2]};
            Freshness& fr_state = rot ? rot_fresh_ : ref_fresh_;
            if (fr_state.update(v, 7, t)) {
                if (rot) {
                    if (last_rot_sample_ >= 0.0) rot_intervals_.push_back(t - last_rot_sample_);
                    last_rot_sample_ = t;
                }
                std::fprintf(rot ? fo : fr, "%.6f,%.9f,%.9f,%.9f,%.9f,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.2f\n", t, s.q[0], s.q[1], s.q[2],
                             s.q[3], s.gyro[0], s.gyro[1], s.gyro[2], s.acc[0], s.acc[1], s.acc[2], s.temperature);
            }
            (rot ? rot_ : ref_) = s;
        }
    }

    // Hip roll torque to 0 over abort.ramp_down: method A tau_ff -> 0; position mode q_des -> measured q. Logged.
    void ramp_down(const HipCmd& from, std::FILE* fm, std::FILE* fr, std::FILE* fo) {
        std::cout << "[hiproll] ramping the hip roll torque to 0 over " << cfg_.abort.ramp_down << " s ..." << std::endl;
        const double t0 = now();
        const double q_meas = st_[hip_].position;
        auto next = SteadyClock::now();
        while (true) {
            const double a = std::min(1.0, (now() - t0) / std::max(1e-3, cfg_.abort.ramp_down));
            HipCmd h = from;
            h.seg = "abort";
            h.tau_ff = from.tau_ff * (1.0 - a);
            if (from.position_mode) h.q_des = from.q_des + (q_meas - from.q_des) * a;
            be_.write(commands(h));
            if (fast_) sim_t_ += dt_;
            refresh_state();
            sample_imus(now(), fr, fo);
            CheckInput in;
            write_motor_row(fm, now(), h, in);
            if (a >= 1.0 || g_sigint >= 2) break;
            if (!fast_) {
                next += std::chrono::microseconds(cfg_.loop_period_us);
                std::this_thread::sleep_until(std::max(next, SteadyClock::now()));
            }
        }
    }

    const Config& cfg_;
    const std::array<MotorInfo, N>& info_;
    Backend& be_;
    char leg_;
    bool dry_, fast_;
    fs::path dir_;
    std::string stem_;
    int hip_{2};
    double dt_{0.002};
    std::array<double, N> kp_w_{}, kd_w_{}, lo_{}, hi_{}, hold_{};
    std::array<MotorState, N> st_{};
    ImuSample ref_{}, rot_{};
    std::array<Freshness, N> motor_fresh_{};
    Freshness ref_fresh_, rot_fresh_;
    Quat pelvis_ref_{1, 0, 0, 0}, link_ref_{1, 0, 0, 0};
    bool pelvis_ref_valid_{false}, link_ref_valid_{false};
    std::FILE* events_{nullptr};
    SteadyClock::time_point t0_;
    double sim_t_{0.0};
    int overruns_{0};
    std::string phase_;
    std::string abort_reason_;
    std::vector<std::string> phase_log_;
    LineReader input_;
    HipCmd last_hip_;
};

// Hip roll axis in the pelvis frame at hip_yaw = 0, from the URDF joint origins (only rpy about z occurs between
// the pelvis and the hip roll joint in robot.urdf: right_hip_yaw rpy 0 0 pi). Used by the dry-run plant only; the
// analysis computes it again from the URDF.
Vec3 urdf_hip_roll_axis(char leg) {
    // left_hip_roll axis (-1, 0, 0) in left_hip_rotation (no rotation from the pelvis); right: same axis, the right
    // hip_yaw origin is rotated by pi about z -> (+1, 0, 0) in the pelvis frame.
    return leg == 'L' ? Vec3{-1.0, 0.0, 0.0} : Vec3{1.0, 0.0, 0.0};
}

bool ask_yes(const std::string& msg) {
    std::cout << msg << "  [y + Enter = yes] " << std::flush;
    std::string line;
    if (!std::getline(std::cin, line)) return false;
    return line == "y" || line == "Y";
}

}  // namespace

int main(int argc, char* argv[]) {
    if (argc < 4) {
        std::cerr << "Usage: " << argv[0] << " <motor.yaml> <hiproll_static.yaml> <output_dir> --leg L|R [--dry-run [--fast] [--fault <name>@<t>]]\n"
                  << "  faults (dry run): torque velocity link pelvis temp other_torque comm_motor comm_imu tauff_ignored torque_overread;"
                  << " t = program time in s" << std::endl;
        return 1;
    }
    char leg = 0;
    bool dry = false, fast = false;
    std::string fault;
    double fault_t = -1.0;
    for (int i = 4; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--leg" && i + 1 < argc) {
            const std::string l = argv[++i];
            if (l == "L" || l == "R") leg = l[0];
        } else if (a == "--dry-run") {
            dry = true;
        } else if (a == "--fast") {
            fast = true;
        } else if (a == "--fault" && i + 1 < argc) {
            const std::string f = argv[++i];
            const auto k = f.find('@');
            if (k == std::string::npos) {
                std::cerr << "--fault needs <name>@<t>" << std::endl;
                return 1;
            }
            fault = f.substr(0, k);
            fault_t = std::stod(f.substr(k + 1));
        } else {
            std::cerr << "Unknown argument " << a << std::endl;
            return 1;
        }
    }
    if (leg == 0) {
        std::cerr << "--leg L or --leg R is required." << std::endl;
        return 1;
    }
    if ((fast || !fault.empty()) && !dry) {
        std::cerr << "--fast and --fault are dry-run options." << std::endl;
        return 1;
    }
    std::signal(SIGINT, on_sigint);

    const auto info = load_motor_info(argv[1]);
    Config cfg = load_config(argv[2], leg);
    cfg.dry.fault = fault;
    cfg.dry.fault_time = fault_t;
    const int hip = leg == 'L' ? 2 : 3;
    if (!info[hip].unitree && cfg.method == "A") {
        std::cerr << "[hiproll] method A expects the Unitree hip roll driver (tau_ff in the command)." << std::endl;
        return 1;
    }

    // sensor types for the record
    std::string ref_type = "dry_run", rot_type = "dry_run", ref_dev, rot_dev;
    if (!dry) {
        for (const auto& s : YAML::LoadFile(cfg.sensor_config)["sensors"]) {
            const int idx = s["index"].as<int>();
            if (idx == cfg.imu_ref_index) {
                ref_type = s["type"].as<std::string>();
                ref_dev = s["device"].as<std::string>("");
            }
            if (idx == cfg.imu_rot_index) {
                rot_type = s["type"].as<std::string>();
                rot_dev = s["device"].as<std::string>("");
            }
        }
    }

    const std::string stamp = now_stamp("%Y%m%d_%H%M%S");
    const std::string stem = "hiproll_" + stamp + "_" + std::string(1, leg) + (dry ? "_dryrun" : "");
    const fs::path dir = fs::path(argv[3]) / stem;
    fs::create_directories(dir);
    fs::copy_file(argv[2], dir / (stem + "_config.yaml"), fs::copy_options::overwrite_existing);
    fs::copy_file(argv[1], dir / (stem + "_motor.yaml"), fs::copy_options::overwrite_existing);
    if (fs::exists(cfg.urdf_file)) fs::copy_file(cfg.urdf_file, dir / (stem + "_robot.urdf"), fs::copy_options::overwrite_existing);
    if (!dry && fs::exists(cfg.sensor_config)) fs::copy_file(cfg.sensor_config, dir / (stem + "_sensor.yaml"), fs::copy_options::overwrite_existing);

    std::cout << "[hiproll] " << (dry ? "DRY RUN (simulated rig, no hardware opened)" : "REAL RIG") << ", leg " << leg << " ("
              << kJointNames[hip] << "), method " << cfg.method << ", log " << dir << std::endl;
    std::cout << "[hiproll] hip roll walking gains: kp " << info[hip].kp_driver * info[hip].to_joint() << " N*m/rad, kd "
              << info[hip].kd_driver * info[hip].to_joint() << " N*m*s/rad (joint side); method A kd " << cfg.kd_a << std::endl;
    if (!dry) {
        std::cout << "[hiproll] Check before starting (guide section 1):\n"
                  << "  - pelvis plate pressed onto the rail (bolts / toggle clamps), not only resting on the guide blocks\n"
                  << "  - the two long base rails clamped to the table\n"
                  << "  - rotation IMU holder screwed to the roll housing back cover (M3 x2), cable with slack\n"
                  << "  - the tested leg is NOT clamped yet (axis calibration first); clamp plate and screws ready\n"
                  << "  - one person holds the emergency stop" << std::endl;
        if (!ask_yes("[hiproll] All done?")) return 0;
    }

    std::unique_ptr<Backend> backend;
    RealBackend* real = nullptr;
    if (dry) {
        backend = std::make_unique<DryBackend>(cfg.dry, hip, urdf_hip_roll_axis(leg));
    } else {
        auto r = std::make_unique<RealBackend>(argv[1], cfg, info);
        real = r.get();
        backend = std::move(r);
    }

    Test test(cfg, info, *backend, leg, dry, fast, dir, stem);
    std::string status = "done";
    double temp_start = 0.0, temp_end = 0.0;
    int exit_code = 0;
    auto write_meta = [&]() {
        std::ofstream m(dir / (stem + "_meta.json"));
        m.precision(10);
        std::array<double, N> kpj{}, kdj{};
        for (int i = 0; i < N; ++i) {
            kpj[i] = test.kp_walk(i);
            kdj[i] = test.kd_walk(i);
        }
        std::vector<std::string> phases = test.phase_log();
        std::string pl = "[";
        for (std::size_t i = 0; i < phases.size(); ++i) pl += (i ? ", " : "") + json_str(phases[i]);
        pl += "]";
        m << "{\n"
          << "  \"dry_run\": " << (dry ? "true" : "false") << ",\n"
          << "  \"dry_run_note\": " << json_str(dry ? "SIMULATED rig (hiproll_static.hpp DryPlant); not a measurement" : "") << ",\n"
          << "  \"dry_fault\": " << json_str(fault.empty() ? "" : fault + "@" + std::to_string(fault_t)) << ",\n"
          << "  \"stem\": " << json_str(stem) << ",\n"
          << "  \"start_local_time\": " << json_str(stamp) << ",\n"
          << "  \"git\": " << json_str(HIPROLL_GIT_HASH) << ",\n"
          << "  \"leg\": " << json_str(std::string(1, leg)) << ",\n"
          << "  \"hip_joint\": " << json_str(kJointNames[hip]) << ",\n"
          << "  \"hip_index\": " << hip << ",\n"
          << "  \"method\": " << json_str(cfg.method) << ",\n"
          << "  \"method_a_kd_joint\": " << cfg.kd_a << ",\n"
          << "  \"method_b\": {\"torque_gain\": " << cfg.b_gain << ", \"max_rate\": " << cfg.b_max_rate << ", \"torque_filter\": "
          << cfg.b_tau_filter << ", \"freeze_during_average\": " << (cfg.b_freeze_avg ? "true" : "false") << "},\n"
          << "  \"joint_names\": [";
        for (int i = 0; i < N; ++i) m << (i ? ", " : "") << json_str(kJointNames[i]);
        m << "],\n"
          << "  \"walk_kp_joint\": " << json_arr(kpj) << ",\n"
          << "  \"walk_kd_joint\": " << json_arr(kdj) << ",\n"
          << "  \"loop_period_us\": " << cfg.loop_period_us << ",\n"
          << "  \"sequence\": {\"steps\": " << json_arr(cfg.seq.steps) << ", \"ramp\": " << cfg.seq.ramp << ", \"settle\": " << cfg.seq.settle
          << ", \"average\": " << cfg.seq.average << ", \"repeats\": " << cfg.seq.repeats << ", \"rest\": " << cfg.seq.rest
          << ", \"first_check\": " << (cfg.first_check ? "true" : "false") << ", \"first_check_max\": " << cfg.first_check_max << "},\n"
          << "  \"axis_cal\": {\"still\": " << cfg.still << ", \"amplitude\": " << cfg.sine_amp << ", \"frequency\": " << cfg.sine_freq
          << ", \"cycles\": " << cfg.sine_cycles << "},\n"
          << "  \"imu\": {\"ref_index\": " << cfg.imu_ref_index << ", \"ref_type\": " << json_str(ref_type) << ", \"ref_device\": "
          << json_str(ref_dev) << ", \"rot_index\": " << cfg.imu_rot_index << ", \"rot_type\": " << json_str(rot_type)
          << ", \"rot_device\": " << json_str(rot_dev) << ", \"rot_model\": " << json_str(cfg.imu_rot_model)
          << ", \"quaternion_order\": \"w,x,y,z (sensor to world; columns qw,qx,qy,qz)\", \"gyro\": \"rad/s, sensor frame\""
          << ", \"ref_mount_xyzw\": " << json_arr(cfg.ref_imu_mount_xyzw) << "},\n"
          << "  \"abort\": {\"torque\": " << cfg.abort.torque << ", \"velocity\": " << cfg.abort.velocity << ", \"link_rotation_deg\": "
          << cfg.abort.link_rotation_deg << ", \"pelvis_tilt_deg\": " << cfg.abort.pelvis_tilt_deg << ", \"temperature\": "
          << cfg.abort.temperature << ", \"other_torque_fraction\": " << cfg.abort.other_torque_fraction << ", \"rated_torque\": "
          << json_arr(cfg.abort.rated_torque) << ", \"comm_timeout\": " << cfg.abort.comm_timeout
          << ", \"motor_stale_check\": " << (cfg.abort.motor_stale_check ? "true" : "false") << ", \"motor_stale_time\": "
          << cfg.abort.motor_stale_time << "},\n"
          << "  \"hip_temperature_start\": " << temp_start << ",\n"
          << "  \"hip_temperature_end\": " << temp_end << ",\n"
          << "  \"phases\": " << pl << ",\n"
          << "  \"status\": " << json_str(status) << ",\n"
          << "  \"abort_reason\": " << json_str(test.abort_reason()) << ",\n"
          << "  \"loop_overruns\": " << test.overruns() << "\n"
          << "}\n";
    };
    write_meta();

    try {
        if (real != nullptr) {
            real->start();
            std::this_thread::sleep_for(std::chrono::milliseconds(1000));  // IMU threads
            motor_interface::motor_command_t command[N]{};
            real->manager().write(command);
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            if (cfg.zero_mode == "homing") {
                for (int i = 0; i < N; ++i) home(real->manager(), command, static_cast<uint8_t>(i));
            } else if (cfg.zero_mode == "current") {
                real->manager().set_zero_offset();
                std::this_thread::sleep_for(std::chrono::milliseconds(1000));
            } else {
                throw std::runtime_error("zero_mode must be 'homing' or 'current'.");
            }
        }
        test.refresh_state();
        std::array<double, N> start{};
        for (int i = 0; i < N; ++i) start[i] = test.state()[i].position;
        temp_start = test.state()[hip].temperature;
        test.event("setup", "hip_temperature_start", 0, -1, 0.0, std::to_string(temp_start));
        std::cout << "[hiproll] " << kJointNames[hip] << " temperature at start: " << temp_start << " C" << std::endl;
        const std::array<double, N> goal = cfg.hold_current ? start : cfg.hold_pose;

        // move to the hold pose (straight line at move_speed), every joint position-held
        double dist = 0.0;
        for (int i = 0; i < N; ++i) dist = std::max(dist, std::abs(goal[i] - start[i]));
        const double move_time = std::max(1.0, dist / cfg.move_speed) + 0.5;
        auto hold_hip = [&](double q) {
            HipCmd h;
            h.q_des = q;
            h.kp = test.kp_walk(hip);
            h.kd = test.kd_walk(hip);
            return h;
        };
        test.hold() = start;
        End e = test.run_phase("move_to_hold", PhaseOpts{move_time, ""}, [&](double tp, double, const auto&) {
            const double a = std::min(1.0, tp / std::max(0.5, move_time - 0.5));
            for (int i = 0; i < N; ++i) test.hold()[i] = start[i] + (goal[i] - start[i]) * a;
            HipCmd h = hold_hip(test.hold()[hip]);
            h.seg = "move";
            return h;
        });
        test.hold() = goal;
        double q_hip = goal[hip];

        // 3.1 axis calibration: still, sine, still (hip roll position mode, walking gains)
        const double sine_time = cfg.sine_cycles / cfg.sine_freq;
        const double cal_time = 2 * cfg.still + sine_time;
        auto axis_profile = [&](double tp, double, const auto&) {
            HipCmd h = hold_hip(q_hip);
            h.seg = "still";
            if (tp >= cfg.still && tp < cfg.still + sine_time) {
                h.q_des = q_hip + cfg.sine_amp * std::sin(2 * PI * cfg.sine_freq * (tp - cfg.still));
                h.seg = "sine";
            }
            return h;
        };
        auto hold_profile = [&](const char* seg) {
            return [&, seg](double, double, const auto&) {
                HipCmd h = hold_hip(q_hip);
                h.seg = seg;
                return h;
            };
        };

        // 3.3 load profile (method A: tau_ff with kp 0; method B: q_des loop on the reported torque)
        struct BState {
            double integ{0.0}, tau_f{0.0}, q_prev{0.0};
            bool init{false};
        };
        auto load_profile = [&](const Sequence& seq, bool handover_in, bool handback_out, bool wait_after, BState* bp) {
            const double t_in = handover_in && cfg.method == "A" ? cfg.handover : 0.0;
            const double t_seq = seq.duration();
            return [&, bp, seq, t_in, t_seq, handback_out, wait_after](double tp, double dt, const std::array<MotorState, N>& st) {
                BState& b = *bp;
                HipCmd h = hold_hip(q_hip);
                const double kpw = test.kp_walk(hip), kdw = test.kd_walk(hip);
                if (tp < t_in) {  // method A hand-over: kp -> 0, kd -> kd_a, tau_ff 0
                    const double a = tp / t_in;
                    h.kp = kpw * (1 - a);
                    h.kd = kdw + (cfg.kd_a - kdw) * a;
                    h.seg = "handover";
                    h.position_mode = false;
                    return h;
                }
                const double ts = tp - t_in;
                SequencePoint p = seq.at(ts);
                const char* seg = p.seg;
                if (ts >= t_seq) {
                    p.target = 0.0;
                    p.rep = 0;
                    p.step = -1;
                    seg = wait_after ? "wait" : (handback_out ? "handback" : "end");
                }
                h.rep = p.rep;
                h.step = p.step;
                h.target = p.target;
                h.seg = seg;
                if (cfg.method == "A") {
                    h.position_mode = false;
                    h.kp = 0.0;
                    h.kd = cfg.kd_a;
                    h.tau_ff = p.target;
                    if (ts >= t_seq && handback_out) {  // kp back up around the measured angle
                        const double a = std::min(1.0, (ts - t_seq) / cfg.handover);
                        if (!b.init) {
                            b.q_prev = st[hip].position;
                            b.init = true;
                        }
                        h.q_des = b.q_prev;
                        h.kp = kpw * a;
                        h.kd = cfg.kd_a + (kdw - cfg.kd_a) * a;
                        h.position_mode = a >= 1.0;
                    }
                    return h;
                }
                // method B
                if (!b.init) {
                    b.q_prev = q_hip;
                    b.tau_f = st[hip].torque;
                    b.init = true;
                }
                b.tau_f += dt / (cfg.b_tau_filter + dt) * (st[hip].torque - b.tau_f);
                if (!(cfg.b_freeze_avg && std::string(seg) == "avg")) {
                    b.integ = std::clamp(b.integ + cfg.b_gain * (p.target - b.tau_f) * dt, -cfg.b_max_offset, cfg.b_max_offset);
                }
                double q = q_hip + p.target / kpw + b.integ;
                q = std::clamp(q, q_hip - cfg.b_max_offset, q_hip + cfg.b_max_offset);
                q = std::clamp(q, b.q_prev - cfg.b_max_rate * dt, b.q_prev + cfg.b_max_rate * dt);
                b.q_prev = q;
                h.q_des = q;
                h.position_mode = false;  // q_des - q is the load by design; the torque limit guards it
                return h;
            };
        };

        if (e == End::Done) {
            e = test.run_phase("axiscal_pre", PhaseOpts{cal_time, "Axis calibration: tested leg FREE (no clamp plate). Hip roll moves +-" +
                                                                   std::to_string(cfg.sine_amp) + " rad.", true}, axis_profile);
        }
        if (e == End::Done) {
            PhaseOpts o;
            o.prompt = "Attach the clamp plate now (motors keep holding; do not push or pull the leg). The holes must line up with the "
                       "rail without force; if they do not, do NOT force them (that preloads the joint): q to stop. Enter when every "
                       "screw is tight.";
            o.clamped_after = true;
            e = test.run_phase("clamp_attach", o, hold_profile("hold"));
        }
        if (e == End::Done) {
            PhaseOpts o{cfg.baseline, "Baseline, clamped, no load."};
            o.capture_link_ref = true;
            o.link_check = true;
            e = test.run_phase("baseline_pre", o, hold_profile("baseline"));
        }
        BState b_check, b_load;
        if (e == End::Done && cfg.first_check) {
            SequenceCfg c = cfg.seq;
            c.steps = Sequence::clipped(cfg.seq.steps, cfg.first_check_max);
            c.repeats = 1;
            const Sequence seq(c, 0);  // rep 0 = check run
            // a timed phase for the check run, then a waiting phase (load_confirm) that keeps the hip roll as it is
            PhaseOpts o{seq.duration() + (cfg.method == "A" ? cfg.handover : 0.0),
                        "Check run up to +-" + std::to_string(cfg.first_check_max) + " N*m."};
            o.link_check = true;
            o.print_holds = true;
            e = test.run_phase("load_check", o, load_profile(seq, true, false, true, &b_check));
            if (e == End::Done) {
                PhaseOpts w;
                std::cout << test.check_run_report(cfg.method, Sequence(cfg.seq, 1).max_abs_target(), cfg.abort.torque) << std::endl;
                test.event("load_check", "check_run_report", 0, -1, 0.0, "printed");
                w.prompt = "Check run done. Clamp, jig and IMU holder OK, the holds above and the check-run verdict OK? Enter = full sequence.";
                w.link_check = true;
                // keep the hip roll as it is now (method A: kp 0, tau 0; method B: last q_des)
                const HipCmd last = test.last_hip();
                e = test.run_phase("load_confirm", w, [&, last](double, double, const auto&) {
                    HipCmd h = last;
                    h.seg = "wait";
                    h.tau_ff = 0.0;
                    h.target = 0.0;
                    return h;
                });
                if (cfg.method == "B") q_hip = test.last_hip().q_des;
            }
        }
        if (e == End::Done) {
            const Sequence seq(cfg.seq, 1);
            // after the check run method A is already in torque mode (no hand-over in); it always hands back at the end
            const bool handover = !cfg.first_check;
            const double extra = cfg.method == "A" ? (handover ? 2 : 1) * cfg.handover : 0.5;
            PhaseOpts o{seq.duration() + extra, "Full sequence: " + std::to_string(cfg.seq.repeats) + " repetitions to +-" +
                                                    std::to_string(seq.max_abs_target()) + " N*m."};
            o.link_check = true;
            o.print_holds = true;
            e = test.run_phase("load", o, load_profile(seq, handover, true, false, &b_load));
            q_hip = test.last_hip().q_des;  // A: the angle the hand-back closed kp around; B: the last q_des
        }
        if (e == End::Done) {
            PhaseOpts o{cfg.baseline, "Baseline after loading, clamped."};
            o.link_check = true;
            e = test.run_phase("baseline_post", o, hold_profile("baseline"));
        }
        if (e == End::Done) {
            PhaseOpts o;
            o.prompt = "Remove the clamp plate now (motors keep holding). Enter when the leg is free.";
            o.unclamped_after = true;
            e = test.run_phase("clamp_remove", o, hold_profile("hold"));
        }
        if (e == End::Done) {
            e = test.run_phase("axiscal_post", PhaseOpts{cal_time, "Axis calibration again (did the IMU move during the test?)."}, axis_profile);
        }
        status = e == End::Done ? "done" : (e == End::Abort ? "abort" : "stopped");
        temp_end = test.state()[hip].temperature;
        test.event("end", "hip_temperature_end", 0, -1, 0.0, std::to_string(temp_end));
        std::cout << "[hiproll] " << kJointNames[hip] << " temperature at end: " << temp_end << " C" << std::endl;
    } catch (const std::exception& ex) {
        std::cerr << "[hiproll] " << ex.what() << std::endl;
        status = std::string("error: ") + ex.what();
        exit_code = 1;
    }

    backend->damp(cfg.damping_kd);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    if (real != nullptr) real->stop();
    write_meta();
    std::cout << "[hiproll] " << status << (test.abort_reason().empty() ? "" : " (" + test.abort_reason() + ")") << ". Loop overruns: "
              << test.overruns() << ". Files in " << dir << "\n[hiproll] Analyse: python3 tools/hiproll_static/analyze_hiproll_static.py "
              << dir << std::endl;
    return status == "done" ? exit_code : 2;
}
