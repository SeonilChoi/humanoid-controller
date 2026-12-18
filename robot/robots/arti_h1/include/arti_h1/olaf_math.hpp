#ifndef ARTI_H1_OLAF_MATH_HPP_
#define ARTI_H1_OLAF_MATH_HPP_

// Pure numerics of the Olaf controller (no robot I/O, no ROS, Eigen only), so the host parity test
// (robot/robots/arti_h1/tests/test_olaf_parity.cpp) runs exactly the code ArtiH1 runs. Each function mirrors one piece
// of the training env (humanoid-sim tasks/direct/olaf/olaf_env.py, ArtiH1OlafEnv), named next to it. The arithmetic is
// the one ArtiH1 always used; keep the order of operations when changing anything here.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace robot {
namespace olaf {

constexpr std::size_t kNumJoints = 12;
constexpr std::size_t kWalkObservationSize = 80;
constexpr std::size_t kStandObservationSize = 79;
constexpr double kPi = 3.14159265358979323846;

using JointArray = std::array<double, kNumJoints>;

inline double wrap_angle(double a) { return std::atan2(std::sin(a), std::cos(a)); }

inline double yaw_of(const Eigen::Matrix3d& R) { return std::atan2(R(1, 0), R(0, 0)); }

inline void append_vector(const Eigen::Vector3d& value, std::vector<double>& vector) {
    vector.push_back(value.x());
    vector.push_back(value.y());
    vector.push_back(value.z());
}

// ArtiH1OlafEnv._walk_blend (+ the projection in _sample_commands): inverse-distance blend of the knn nearest clip keys,
// distances scaled by the command span; the commanded path velocity becomes the blend of those keys.
inline std::array<double, 3> project_walk(const std::array<double, 3>& g,
                                          const std::vector<std::array<double, 3>>& keys,
                                          const std::array<std::array<double, 2>, 3>& range, int knn) {
    std::array<double, 3> scale{};
    for (std::size_t i = 0; i < 3; ++i) scale[i] = 1.0 / (range[i][1] - range[i][0]);
    std::vector<std::pair<double, std::size_t>> d;
    d.reserve(keys.size());
    for (std::size_t k = 0; k < keys.size(); ++k) {
        double s = 0.0;
        for (std::size_t i = 0; i < 3; ++i) s += std::pow((g[i] - keys[k][i]) * scale[i], 2);
        d.emplace_back(std::sqrt(s), k);
    }
    const std::size_t n = std::min<std::size_t>(static_cast<std::size_t>(knn), d.size());
    std::partial_sort(d.begin(), d.begin() + n, d.end());
    std::array<double, 3> out{};
    double wsum = 0.0;
    for (std::size_t j = 0; j < n; ++j) {
        const double w = 1.0 / (d[j].first + 1e-3);
        wsum += w;
        for (std::size_t i = 0; i < 3; ++i) out[i] += w * keys[d[j].second][i];
    }
    for (auto& v : out) v /= wsum;
    return out;
}

// Actor observation (ArtiH1OlafEnv._get_observations 'policy', actor_state_estimator), policy joint order:
//   [0:3] pelvis position in the path frame (x, y) and height, [3:9] path_R_pelvis first two columns (row-major),
//   [9:12] pelvis velocity (pelvis frame), [12:15] gyro (pelvis frame), [15:27] joint pos - default, [27:39] joint vel,
//   [39:51] a(t), [51:63] a(t-1), [63:75] motor temperatures (clip, scaled to [-1, 1]),
//   walking: [75:77] gait phase (cos, sin), [77:80] path velocity g; standing: [75:79] g = (dz, roll, pitch, yaw).
struct ObservationInput {
    std::array<double, 3> path{};                              // path frame x, y, psi (estimator world)
    Eigen::Vector3d pos{Eigen::Vector3d::Zero()};              // estimated pelvis position (estimator world)
    Eigen::Matrix3d R{Eigen::Matrix3d::Identity()};            // estimated world_R_pelvis
    Eigen::Vector3d vel{Eigen::Vector3d::Zero()};              // estimated pelvis velocity (estimator world)
    Eigen::Vector3d gyro{Eigen::Vector3d::Zero()};             // bias-corrected gyro, pelvis frame
    JointArray joint_pos{};
    JointArray default_pose{};
    JointArray joint_vel{};
    JointArray action{};                                       // a(t)
    JointArray action_prev{};                                  // a(t-1)
    JointArray temperature{};                                  // deg C
    std::array<double, 2> thermal_clip{70.0, 85.0};
    bool walking{false};
    double phase{0.0};
    std::array<double, 4> g{};
};

inline void build_observation(const ObservationInput& in, std::vector<double>& observation) {
    // pelvis pose / velocity relative to the path frame
    const double psi = in.path[2];
    const double c = std::cos(psi), s = std::sin(psi);
    const double dx = in.pos.x() - in.path[0], dy = in.pos.y() - in.path[1];
    observation.push_back(c * dx + s * dy);                       // [0:3] position in the path frame, height
    observation.push_back(-s * dx + c * dy);
    observation.push_back(in.pos.z());
    const Eigen::Matrix3d path_R_root = Eigen::AngleAxisd(-psi, Eigen::Vector3d::UnitZ()).toRotationMatrix() * in.R;
    for (int r = 0; r < 3; ++r) {                                  // [3:9] first two columns, row-major
        observation.push_back(path_R_root(r, 0));
        observation.push_back(path_R_root(r, 1));
    }
    append_vector(in.R.transpose() * in.vel, observation);        // [9:12] pelvis frame velocity
    append_vector(in.gyro, observation);                           // [12:15] gyro, pelvis frame
    for (std::size_t i = 0; i < kNumJoints; ++i) {                 // [15:27] joint pos - default pose
        observation.push_back(in.joint_pos[i] - in.default_pose[i]);
    }
    for (std::size_t i = 0; i < kNumJoints; ++i) {                 // [27:39] joint velocities
        observation.push_back(in.joint_vel[i]);
    }
    for (const double action : in.action) observation.push_back(action);        // [39:51] a(t)
    for (const double action : in.action_prev) observation.push_back(action);   // [51:63] a(t-1)
    const double t_mid = 0.5 * (in.thermal_clip[0] + in.thermal_clip[1]);
    const double t_half = 0.5 * (in.thermal_clip[1] - in.thermal_clip[0]);
    for (std::size_t i = 0; i < kNumJoints; ++i) {                 // [63:75] motor temperatures
        const double temp = in.temperature[i];
        observation.push_back((std::clamp(temp, in.thermal_clip[0], in.thermal_clip[1]) - t_mid) / t_half);
    }
    if (in.walking) {
        observation.push_back(std::cos(2.0 * kPi * in.phase));     // [75:77] gait phase
        observation.push_back(std::sin(2.0 * kPi * in.phase));
        for (std::size_t i = 0; i < 3; ++i) observation.push_back(in.g[i]);   // [77:80] path velocity
    } else {
        for (std::size_t i = 0; i < 4; ++i) observation.push_back(in.g[i]);   // [75:79] torso dz roll pitch yaw
    }
}

// One control step of the clock, the standing g follow and the path frame (ArtiH1OlafEnv._pre_physics_step and
// _step_path on the estimator path frame): walking advances the phase and integrates g; standing moves g toward
// g_target at stand_rate and converges the path frame to the feet midpoint and the mean sole heading. Then the path
// frame is kept within path_max_distance / path_max_yaw of the pelvis.
struct AdvanceInput {
    bool walking{false};
    double dt{0.02};
    double walk_period{0.8};
    std::array<double, 4> g_target{};
    std::array<double, 4> stand_rate{};
    std::array<Eigen::Vector3d, 2> feet_world{};               // estimated soles (estimator world)
    std::array<double, 2> feet_yaw{};                          // estimated sole yaw (left, right foot link)
    double stand_path_tau{0.5};
    Eigen::Vector3d pos{Eigen::Vector3d::Zero()};              // estimated pelvis position
    double root_yaw{0.0};                                      // estimated pelvis yaw
    double path_max_distance{0.10};
    double path_max_yaw{0.35};
};

inline void advance(const AdvanceInput& in, double& phase, std::array<double, 3>& path, std::array<double, 4>& g) {
    const double dt = in.dt;
    if (in.walking) {
        phase = std::fmod(phase + dt / in.walk_period, 1.0);
        const double psi = path[2];
        path[0] += (std::cos(psi) * g[0] - std::sin(psi) * g[1]) * dt;
        path[1] += (std::sin(psi) * g[0] + std::cos(psi) * g[1]) * dt;
        path[2] = psi + g[2] * dt;
    } else {
        for (std::size_t i = 0; i < 4; ++i) {
            const double step = in.stand_rate[i] * dt;
            g[i] += std::clamp(in.g_target[i] - g[i], -step, step);
        }
        // converge toward the feet midpoint and the mean sole heading (right foot link faces -x: yaw + pi)
        const double yl = in.feet_yaw[0], yr = in.feet_yaw[1] + kPi;
        const double psi_f = std::atan2(std::sin(yl) + std::sin(yr), std::cos(yl) + std::cos(yr));
        const double a = 1.0 - std::exp(-dt / in.stand_path_tau);
        path[0] += a * (0.5 * (in.feet_world[0].x() + in.feet_world[1].x()) - path[0]);
        path[1] += a * (0.5 * (in.feet_world[0].y() + in.feet_world[1].y()) - path[1]);
        path[2] += a * wrap_angle(psi_f - path[2]);
    }
    // keep the path frame within a bounded distance of the torso
    const double ex = path[0] - in.pos.x(), ey = path[1] - in.pos.y();
    const double dist = std::max(std::hypot(ex, ey), 1e-6);
    const double k = std::min(1.0, in.path_max_distance / dist);
    path[0] = in.pos.x() + ex * k;
    path[1] = in.pos.y() + ey * k;
    path[2] = in.root_yaw + std::clamp(wrap_angle(path[2] - in.root_yaw), -in.path_max_yaw, in.path_max_yaw);
}

// Runtime chain at the actuator rate (ArtiH1OlafEnv._apply_action, paper Sec. VII-C): first-order hold from q_des_prev
// to q_des over n ticks, slew limit (rad per tick), first-order low-pass.
inline double lowpass_alpha(double hz, double actuator_rate) {
    return hz > 0.0 ? 1.0 - std::exp(-2.0 * kPi * hz / actuator_rate) : 1.0;
}

inline double slew_per_tick(double rate_limit, double actuator_rate) {
    return rate_limit > 0.0 ? rate_limit / actuator_rate : 1e9;
}

// Ticks per control period (control_dt * actuator_rate, at least 1)
inline int servo_ticks(double control_dt, double actuator_rate) {
    return std::max(1, static_cast<int>(std::lround(control_dt * actuator_rate)));
}

// One servo tick: tick counts the ticks since the last q_des (0 right after it), saturating at n.
inline void servo_tick(int& tick, int n, double slew, double alpha, const JointArray& q_des_prev,
                       const JointArray& q_des, JointArray& q_filt) {
    tick = std::min(tick + 1, n);
    const double k = static_cast<double>(tick) / n;
    for (std::size_t i = 0; i < kNumJoints; ++i) {
        double u = q_des_prev[i] + k * (q_des[i] - q_des_prev[i]);
        u = std::clamp(u, q_filt[i] - slew, q_filt[i] + slew);
        q_filt[i] += alpha * (u - q_filt[i]);
    }
}

// Policy switch = env reset (ArtiH1OlafEnv.live_set_mode / _reset_idx): the measured pose as an action
inline double pose_action(double q, double default_q, double scale) {
    return std::clamp((q - default_q) / scale, -1.0, 1.0);
}

} // namespace olaf
} // namespace robot

#endif // ARTI_H1_OLAF_MATH_HPP_
