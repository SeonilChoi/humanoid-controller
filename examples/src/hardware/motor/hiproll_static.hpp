// Hip roll static compliance test: hardware-independent core (no yaml-cpp, no motor / sensor libraries), used by
// example_hiproll_static.cpp. Holds the load sequence, the abort checks of the test guide (section 4), quaternion
// helpers and the dry-run plant (simulated rig for checking the sequence and the abort conditions without power).
#ifndef EXAMPLES_HIPROLL_STATIC_HPP_
#define EXAMPLES_HIPROLL_STATIC_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <random>
#include <sstream>
#include <string>
#include <vector>

namespace hiproll {

constexpr int N = 12;
constexpr double PI = 3.14159265358979323846;
constexpr double DEG = PI / 180.0;

// Isaac joint order = motor id - 1 (same as robot::ArtiH1, example_sysid).
constexpr const char* kJointNames[N] = {
    "left_hip_yaw",     "right_hip_yaw",     "left_hip_roll",   "right_hip_roll",
    "left_hip_pitch",   "right_hip_pitch",   "left_knee",       "right_knee",
    "left_ankle_pitch", "right_ankle_pitch", "left_ankle_roll", "right_ankle_roll",
};

// ---------------------------------------------------------------------------------------------------------------
// Quaternions (w, x, y, z), Hamilton product, sensor to world (as XsensMti / Iahrs output).
using Quat = std::array<double, 4>;
using Vec3 = std::array<double, 3>;

inline Quat qmul(const Quat& a, const Quat& b) {
    return {a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
            a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
            a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
            a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]};
}

inline Quat qconj(const Quat& q) { return {q[0], -q[1], -q[2], -q[3]}; }

inline Quat qnorm(const Quat& q) {
    const double n = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (n < 1e-12) return {1.0, 0.0, 0.0, 0.0};
    return {q[0] / n, q[1] / n, q[2] / n, q[3] / n};
}

inline Quat qaxis(const Vec3& axis, double angle) {
    const double n = std::sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
    const double s = std::sin(angle / 2) / n;
    return {std::cos(angle / 2), axis[0] * s, axis[1] * s, axis[2] * s};
}

// Rotation angle of q (rad, 0..pi).
inline double qangle(const Quat& q) { return 2.0 * std::acos(std::min(1.0, std::abs(qnorm(q)[0]))); }

// v rotated by q.
inline Vec3 qrot(const Quat& q, const Vec3& v) {
    const Quat r = qmul(qmul(q, {0.0, v[0], v[1], v[2]}), qconj(q));
    return {r[1], r[2], r[3]};
}

// Running mean of quaternions (sign-aligned sum, normalised on read); fine for a cloud spread over a few degrees.
struct QuatMean {
    Quat sum{0.0, 0.0, 0.0, 0.0};
    int count{0};
    void add(const Quat& q) {
        const double d = sum[0] * q[0] + sum[1] * q[1] + sum[2] * q[2] + sum[3] * q[3];
        const double s = (count > 0 && d < 0.0) ? -1.0 : 1.0;
        for (int i = 0; i < 4; ++i) sum[i] += s * q[i];
        ++count;
    }
    Quat mean() const { return qnorm(sum); }
};

// Tilt (rad) between the gravity direction seen by orientation q and by q_ref (pelvis roll / pitch change; yaw ignored).
inline double tilt_change(const Quat& q, const Quat& q_ref) {
    const Vec3 up{0.0, 0.0, 1.0};
    const Vec3 a = qrot(qconj(q), up), b = qrot(qconj(q_ref), up);
    const double c = std::clamp(a[0] * b[0] + a[1] * b[1] + a[2] * b[2], -1.0, 1.0);
    return std::acos(c);
}

// Rotation (rad) of dq without its component about the vertical. dq is a left difference in the reference (pelvis) IMU
// frame, q_rel(t) * conj(q_rel_ref) with q_rel = conj(q_ref) * q_rot; q_ref is the current reference IMU orientation.
// A heading drift of either AHRS (each has its own heading reference) shows up in dq as a rotation about the vertical
// only: 12-02 robot (hiproll_20261202_111650_R) the pelvis Xsens heading ran at -0.17 deg/s on the bolted pelvis and the
// total angle reached 2.1 deg in 12 s of an unloaded baseline, while the heading-free part stayed below 0.06 deg. The hip
// roll axis is horizontal, so a real roll-housing rotation (and any tilt) is kept in full; a rotation about the vertical
// (yaw slip) is not checked here.
inline double rotation_without_heading(const Quat& dq, const Quat& q_ref) {
    Quat q = qnorm(dq);
    if (q[0] < 0.0) q = {-q[0], -q[1], -q[2], -q[3]};
    const double s = std::sqrt(q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (s < 1e-12) return 0.0;
    const double ang = 2.0 * std::atan2(s, q[0]);
    Vec3 v{q[1] / s * ang, q[2] / s * ang, q[3] / s * ang};
    const Vec3 up = qrot(qconj(q_ref), {0.0, 0.0, 1.0});
    const double c = v[0] * up[0] + v[1] * up[1] + v[2] * up[2];
    for (int i = 0; i < 3; ++i) v[i] -= c * up[i];
    return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

// ---------------------------------------------------------------------------------------------------------------
// Load sequence (guide 3.3): per repetition the target list, each step = ramp + settle + averaging window; a rest at
// 0 N*m between repetitions.
struct SequenceCfg {
    std::vector<double> steps;   // N*m
    double ramp{0.5};            // s, linear ramp from the previous target
    double settle{1.0};          // s, first part of the hold (not averaged)
    double average{2.0};         // s, last part of the hold (averaged)
    int repeats{3};
    double rest{10.0};           // s at rest_level between repetitions
    double rest_level{0.0};      // N*m between repetitions and before the first step (one-sided stop: the preload)
};

// Minimum-jerk blend 0 -> 1 (zero velocity and acceleration at both ends); peak rate 1.875 / T.
inline double min_jerk(double a) {
    a = std::clamp(a, 0.0, 1.0);
    return a * a * a * (10.0 - 15.0 * a + 6.0 * a * a);
}

struct SequencePoint {
    int rep{0};          // 1-based repetition (0 = rest)
    int step{-1};        // 0-based step inside the repetition (-1 = rest / done)
    double target{0.0};  // N*m, the (ramped) target now
    double step_target{0.0};  // N*m, the step's final target
    const char* seg{"done"};  // ramp / settle / avg / rest / done
};

class Sequence {
public:
    Sequence() = default;

    Sequence(const SequenceCfg& cfg, int first_rep) : cfg_(cfg), first_rep_(first_rep) {
        if (cfg_.steps.empty()) cfg_.steps = {0.0};
        step_time_ = cfg_.ramp + cfg_.settle + cfg_.average;
        rep_time_ = step_time_ * static_cast<double>(cfg_.steps.size());
    }

    // Steps of 'steps' with |target| <= max_abs, consecutive duplicates removed (the first +-4 N*m check run).
    static std::vector<double> clipped(const std::vector<double>& steps, double max_abs) {
        std::vector<double> out;
        for (const double s : steps) {
            if (std::abs(s) > max_abs + 1e-9) continue;
            if (!out.empty() && std::abs(out.back() - s) < 1e-9) continue;
            out.push_back(s);
        }
        return out;
    }

    double duration() const { return cfg_.repeats * rep_time_ + std::max(0, cfg_.repeats - 1) * cfg_.rest; }

    double max_abs_target() const {
        double m = 0.0;
        for (const double s : cfg_.steps) m = std::max(m, std::abs(s));
        return m;
    }

    SequencePoint at(double t) const {
        SequencePoint p;
        if (t < 0.0) t = 0.0;
        const double block = rep_time_ + cfg_.rest;
        for (int r = 0; r < cfg_.repeats; ++r) {
            const double t0 = r * block;
            if (t < t0 + rep_time_) {
                const double tr = t - t0;
                const int k = std::min(static_cast<int>(tr / step_time_), static_cast<int>(cfg_.steps.size()) - 1);
                const double ts = tr - k * step_time_;
                // the first step of a repetition ramps from the rest level
                const double from = k == 0 ? cfg_.rest_level : cfg_.steps[k - 1];
                const double to = cfg_.steps[k];
                p.rep = first_rep_ + r;
                p.step = k;
                p.step_target = to;
                if (ts < cfg_.ramp) {
                    p.target = from + (to - from) * ts / cfg_.ramp;
                    p.seg = "ramp";
                } else {
                    p.target = to;
                    p.seg = ts < cfg_.ramp + cfg_.settle ? "settle" : "avg";
                }
                return p;
            }
            if (r < cfg_.repeats - 1 && t < t0 + block) {
                p.rep = first_rep_ + r;
                p.step = -1;
                p.target = cfg_.rest_level;
                p.step_target = cfg_.rest_level;
                p.seg = "rest";
                return p;
            }
        }
        p.target = cfg_.steps.back();
        p.step_target = p.target;
        return p;
    }

private:
    SequenceCfg cfg_;
    int first_rep_{1};
    double step_time_{3.5};
    double rep_time_{0.0};
};

// ---------------------------------------------------------------------------------------------------------------
// Abort conditions (guide section 4) plus the generic limits of example_sysid.
struct AbortCfg {
    double torque{11.0};              // |tau| of the tested hip roll, N*m (reported)
    double command_torque{13.0};      // |kp (q_des - q) + tau_ff| of the tested hip roll, N*m (independent of the reading)
    double velocity{0.5};             // |dq| of the tested hip roll, rad/s
    double link_rotation_deg{2.0};    // roll housing vs pelvis since the clamped baseline, heading part removed
    double pelvis_tilt_deg{1.0};      // pelvis IMU roll / pitch change since the start
    double temperature{60.0};         // tested hip roll motor, deg C
    double other_torque_fraction{0.8};
    std::array<double, N> rated_torque{};  // N*m per joint
    double comm_timeout{0.05};        // s without a new IMU sample
    // A motor whose (pos, vel, tau) stays bit-identical for motor_stale_time is taken as lost. Longer than the IMU timeout:
    // a still, clamped motor (coarse CubeMars ankle readings in particular) can repeat the same values for > 50 ms; a real
    // link loss is also caught by MotorManager::comm_fault.
    bool motor_stale_check{true};
    double motor_stale_time{0.5};
    double tracking_error{0.3};       // held joints, |q_des - q| rad
    double ramp_down{0.5};            // s, hip roll torque ramp-down after an abort
};

struct CheckInput {
    int hip{2};
    std::array<double, N> q{}, dq{}, tau{}, temp{}, q_des{};
    std::array<bool, N> position_mode{};   // joint is position-held (tracking error checked)
    std::array<double, N> pos_min{}, pos_max{};
    bool motor_comm_fault{false};
    std::string motor_stale;               // name of a stale motor, empty if none
    std::string imu_stale;                 // name of a stale IMU, empty if none
    bool link_valid{false};
    double link_rotation{0.0};             // rad
    double hip_cmd_torque{0.0};            // N*m, tested hip roll kp (q_des - q) + tau_ff (joint side)
    bool pelvis_valid{false};
    double pelvis_tilt{0.0};               // rad
    std::array<uint8_t, N> error{};
};

// Empty string = safe.
inline std::string check(const AbortCfg& a, const CheckInput& in) {
    std::ostringstream why;
    const int h = in.hip;
    if (in.motor_comm_fault) return "motor link fault (MotorManager::comm_fault)";
    if (!in.motor_stale.empty()) return "motor data unchanged for > " + std::to_string(a.motor_stale_time) + " s on " + in.motor_stale;
    if (!in.imu_stale.empty()) return "no new IMU data for > " + std::to_string(a.comm_timeout) + " s on " + in.imu_stale;
    if (std::abs(in.tau[h]) > a.torque) {
        why << kJointNames[h] << " reported torque " << in.tau[h] << " N*m > " << a.torque;
    } else if (std::abs(in.hip_cmd_torque) > a.command_torque) {
        // method B loads through q_des - q and steers q_des by the reported torque, so a reported torque that reads low
        // would hide the real load from the check above; the commanded torque does not depend on that reading
        why << kJointNames[h] << " commanded torque kp (q_des - q) + tau_ff " << in.hip_cmd_torque << " N*m > " << a.command_torque;
    } else if (std::abs(in.dq[h]) > a.velocity) {
        why << kJointNames[h] << " velocity " << in.dq[h] << " rad/s > " << a.velocity << " (clamp loose?)";
    } else if (in.link_valid && in.link_rotation > a.link_rotation_deg * DEG) {
        why << "roll housing rotated " << in.link_rotation / DEG << " deg relative to the pelvis (heading removed) > " << a.link_rotation_deg
            << " (clamp or jig slipping?)";
    } else if (in.pelvis_valid && in.pelvis_tilt > a.pelvis_tilt_deg * DEG) {
        why << "pelvis IMU tilt changed " << in.pelvis_tilt / DEG << " deg > " << a.pelvis_tilt_deg << " (pelvis plate lifting?)";
    } else if (in.temp[h] > a.temperature) {
        why << kJointNames[h] << " temperature " << in.temp[h] << " C > " << a.temperature;
    }
    if (why.tellp() > 0) return why.str();
    for (int i = 0; i < N; ++i) {
        if (i != h && std::abs(in.tau[i]) > a.other_torque_fraction * a.rated_torque[i]) {
            why << kJointNames[i] << " torque " << in.tau[i] << " N*m > " << a.other_torque_fraction << " x rated "
                << a.rated_torque[i];
        } else if (in.q[i] < in.pos_min[i] || in.q[i] > in.pos_max[i]) {
            why << kJointNames[i] << " position " << in.q[i] << " outside motor.yaml range";
        } else if (in.position_mode[i] && std::abs(in.q_des[i] - in.q[i]) > a.tracking_error) {
            why << kJointNames[i] << " tracking error " << in.q_des[i] - in.q[i] << " rad";
        } else if (in.error[i] != 0) {
            why << kJointNames[i] << " driver error code " << static_cast<int>(in.error[i]);
        }
        if (why.tellp() > 0) return why.str();
    }
    return "";
}

// Detects a stream whose value has not changed for longer than a timeout (the drivers keep the last value when a
// sample is lost, so a frozen value is how a lost link looks from here).
struct Freshness {
    std::vector<double> last;
    double last_change{-1.0};
    // Returns true if 'value' is a new sample.
    bool update(const double* value, int n, double t) {
        bool changed = static_cast<int>(last.size()) != n;
        if (!changed) {
            for (int i = 0; i < n; ++i) changed = changed || value[i] != last[i];
        }
        if (changed) {
            last.assign(value, value + n);
            last_change = t;
        }
        if (last_change < 0.0) last_change = t;
        return changed;
    }
    bool stale(double t, double timeout) const { return last_change >= 0.0 && t - last_change > timeout; }
};

// ---------------------------------------------------------------------------------------------------------------
// Dry-run plant: a simulated rig, so the sequence, the logs and every abort condition can be checked without motor
// power (and the analysis script tested end to end). Its numbers are NOT measurements; every file it writes is
// marked dry_run.
struct Command {
    double position{}, velocity{}, torque{}, kp{}, kd{};  // joint side
};

struct MotorState {
    double position{}, velocity{}, torque{}, temperature{};
    uint8_t error{};
};

struct ImuSample {
    Quat q{1.0, 0.0, 0.0, 0.0};
    Vec3 gyro{};
    Vec3 acc{};
    double temperature{25.0};
};

struct DryCfg {
    double compliance{0.013};        // rad/(N*m) between the hip roll rotor (encoder) and the roll housing
    double backlash{0.0};            // rad, total dead band in the same path
    double jig_compliance{0.0003};   // rad/(N*m), housing rotation relative to the pelvis while clamped
    double rotor_inertia{0.025};     // kg m^2, joint side
    double leg_inertia{0.08};        // kg m^2, unclamped leg about the roll axis
    double leg_gravity{3.0};         // N*m/rad, unclamped leg pendulum stiffness about the roll axis
    double friction{0.3};            // N*m*s/rad viscous on the rotor
    double torque_noise{0.05};       // N*m reported torque noise
    double rot_imu_rate{100.0};      // Hz
    double rot_imu_delay{0.012};     // s
    double imu_noise_deg{0.03};
    Vec3 rot_imu_mount_rpy_deg{12.0, -7.0, 95.0};  // rotation IMU mount, arbitrary (the analysis must recover the axis)
    // torque, velocity, link, pelvis, temp, other_torque, comm_motor, comm_imu (abort checks);
    // tauff_ignored (the motor drops tau_ff), torque_overread (reported torque 10 % above the applied one): check-run verdict
    std::string fault;
    bool raw_start{false};           // zero_mode none: motors start at arbitrary raw angles (no homing)
    // clamp: 0 = holds the roll housing both ways; +1 / -1 = one-sided stop that only blocks motion of the hip roll
    // angle in that direction (procedure 'lifted': the jig only stops the leg from swinging outward)
    int stop_dir{0};
    double fault_time{-1.0};         // s (program clock)
};

class DryPlant {
public:
    DryPlant(const DryCfg& cfg, int hip, const Vec3& axis_pelvis, double dt_sub = 0.0005)
    : cfg_(cfg), hip_(hip), axis_(axis_pelvis), dt_sub_(dt_sub), rng_(12345) {
        const auto& r = cfg_.rot_imu_mount_rpy_deg;
        mount_ = qmul(qaxis({0, 0, 1}, r[2] * DEG), qmul(qaxis({0, 1, 0}, r[1] * DEG), qaxis({1, 0, 0}, r[0] * DEG)));
        for (int i = 0; i < N; ++i) {
            state_[i].temperature = 32.0;
            if (cfg_.raw_start) pos_[i] = 2.0 * std::sin(1.7 * (i + 1));  // arbitrary raw encoder angles
            state_[i].position = pos_[i];
        }
        hip_off_ = pos_[hip_];
    }

    void set_clamped(bool clamped) {
        if (clamped && !clamped_) link_clamp_ = link_;
        clamped_ = clamped;
    }

    void step(double t, double dt, const std::array<Command, N>& cmd) {
        const int n = std::max(1, static_cast<int>(std::lround(dt / dt_sub_)));
        const double h = dt / n;
        std::normal_distribution<double> g(0.0, 1.0);
        const bool fault_on = !cfg_.fault.empty() && cfg_.fault_time >= 0.0 && t >= cfg_.fault_time;
        const bool motors_frozen = fault_on && cfg_.fault == "comm_motor";  // motor data frozen, IMUs keep running
        for (int k = 0; k < n && !motors_frozen; ++k) {
            for (int i = 0; i < N; ++i) {
                const double ff = (fault_on && cfg_.fault == "tauff_ignored") ? 0.0 : cmd[i].torque;
                double tau_m = ff + cmd[i].kp * (cmd[i].position - pos_[i]) + cmd[i].kd * (cmd[i].velocity - vel_[i]);
                if (i != hip_) {
                    // held joints: rotor + leg lumped, stiff, gravity-free
                    const double acc = (tau_m - 2.0 * vel_[i]) / 0.05;
                    vel_[i] += acc * h;
                    pos_[i] += vel_[i] * h;
                    tau_out_[i] = tau_m;
                    continue;
                }
                // tested hip roll: rotor (encoder) -- spring c with backlash -- roll housing (link)
                double defl = pos_[i] - hip_off_ - link_;
                const double bl = cfg_.backlash / 2;
                defl = defl > bl ? defl - bl : (defl < -bl ? defl + bl : 0.0);
                const double tau_s = defl / cfg_.compliance + 0.5 * (vel_[i] - link_vel_);  // structural damping
                const double acc = (tau_m - tau_s - cfg_.friction * vel_[i]) / cfg_.rotor_inertia;
                vel_[i] += acc * h;
                pos_[i] += vel_[i] * h;
                const double sd = cfg_.stop_dir;
                const bool pressed = clamped_ && (sd == 0.0 || (sd * (link_ - link_clamp_) >= -1e-9 && sd * tau_s >= 0.0));
                if (pressed) {
                    link_ = link_clamp_ + cfg_.jig_compliance * tau_s;
                    link_vel_ = 0.0;
                } else {
                    const double la = (tau_s - cfg_.leg_gravity * link_ - 0.5 * link_vel_) / cfg_.leg_inertia;
                    link_vel_ += la * h;
                    link_ += link_vel_ * h;
                    if (clamped_ && sd * (link_ - link_clamp_) > 0.0) {  // reached the one-sided stop
                        link_ = link_clamp_;
                        link_vel_ = 0.0;
                    }
                }
                tau_out_[i] = tau_m;
            }
        }
        for (int i = 0; i < N && !motors_frozen; ++i) {
            state_[i].position = pos_[i];
            state_[i].velocity = vel_[i] + 0.002 * g(rng_);
            const double over = (fault_on && cfg_.fault == "torque_overread" && i == hip_) ? 1.10 : 1.0;
            state_[i].torque = over * tau_out_[i] + cfg_.torque_noise * g(rng_);
        }
        if (!motors_frozen) state_[hip_].temperature = 32.0 + 0.002 * t;
        if (fault_on) {
            if (cfg_.fault == "torque") state_[hip_].torque += 12.0;
            if (cfg_.fault == "velocity") state_[hip_].velocity += 0.8;
            if (cfg_.fault == "temp") state_[hip_].temperature = 61.0;
            if (cfg_.fault == "other_torque") state_[(hip_ + 4) % N].torque = 22.0;
            if (cfg_.fault == "link" && link_slip_ < 3.0 * DEG) {  // clamp slipping at 3 deg/s (slow, so only the link check sees it)
                const double d = std::min(3.0 * DEG * dt, 3.0 * DEG - link_slip_);
                link_slip_ += d;
                link_clamp_ += d;
                link_ += d;
            }
            if (cfg_.fault == "pelvis") pelvis_tilt_ = 2.0 * DEG;
        }
        // IMUs: the reference at every step, the rotation IMU at its own rate and delay
        const double nz = cfg_.imu_noise_deg * DEG;
        const Quat pelvis = qaxis({1.0, 0.0, 0.0}, pelvis_tilt_);
        ref_.q = qnorm(qmul(pelvis, qaxis({g(rng_), g(rng_), g(rng_)}, nz)));
        ref_.gyro = {0.001 * g(rng_), 0.001 * g(rng_), 0.001 * g(rng_)};
        ref_.acc = {0.0, 0.0, 9.81};
        history_.push_back({t, link_, link_vel_});
        while (history_.size() > 2 && history_[1][0] <= t - cfg_.rot_imu_delay) history_.erase(history_.begin());
        const bool imu_frozen = fault_on && cfg_.fault == "comm_imu";
        if (!imu_frozen && t - last_rot_ >= 1.0 / cfg_.rot_imu_rate - 1e-9) {
            last_rot_ = t;
            const auto& hs = history_.front();
            const Quat q_link = qmul(pelvis, qaxis(axis_, hs[1]));
            rot_.q = qnorm(qmul(qmul(q_link, mount_), qaxis({g(rng_), g(rng_), g(rng_)}, nz)));
            // body-frame gyro of the rotation IMU: link rate about axis_ (pelvis frame), seen in the IMU frame
            const Vec3 w_p{axis_[0] * hs[2], axis_[1] * hs[2], axis_[2] * hs[2]};
            const Vec3 w_b = qrot(qconj(mount_), qrot(qconj(qaxis(axis_, hs[1])), w_p));
            rot_.gyro = {w_b[0] + 0.002 * g(rng_), w_b[1] + 0.002 * g(rng_), w_b[2] + 0.002 * g(rng_)};
            rot_.acc = qrot(qconj(rot_.q), {0.0, 0.0, 9.81});
        }
    }

    const std::array<MotorState, N>& state() const { return state_; }
    const ImuSample& ref() const { return ref_; }
    const ImuSample& rot() const { return rot_; }

private:
    DryCfg cfg_;
    int hip_;
    Vec3 axis_;
    double dt_sub_;
    std::mt19937 rng_;
    Quat mount_{};
    std::array<double, N> pos_{}, vel_{}, tau_out_{};
    std::array<MotorState, N> state_{};
    double link_{0.0}, link_vel_{0.0}, link_clamp_{0.0};
    double hip_off_{0.0};
    bool clamped_{false};
    double link_slip_{0.0};
    double pelvis_tilt_{0.0};
    double last_rot_{-1e9};
    std::vector<std::array<double, 3>> history_;
    ImuSample ref_{}, rot_{};
};

}  // namespace hiproll

#endif  // EXAMPLES_HIPROLL_STATIC_HPP_
