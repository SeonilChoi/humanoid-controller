#ifndef ARTI_H1_SRC_ARTI_H1_COMMON_HPP_
#define ARTI_H1_SRC_ARTI_H1_COMMON_HPP_

// Constants and helpers shared by the ArtiH1 source files (internal, not installed).

#include <algorithm>
#include <array>
#include <chrono>
#include <string>
#include <stdexcept>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "arti_h1/olaf_math.hpp"

namespace robot {
namespace arti_h1_detail {

using olaf::append_vector;
using olaf::wrap_angle;
using olaf::yaw_of;

inline constexpr std::size_t NUM_JOINTS = olaf::kNumJoints;
// arti_h1_olaf ArtiH1OlafEnv (robot yaml policy.observation: olaf): walking 80, standing 79 (see arti_h1.hpp).
inline constexpr std::size_t OLAF_WALK_OBSERVATION_SIZE = olaf::kWalkObservationSize;
inline constexpr std::size_t OLAF_STAND_OBSERVATION_SIZE = olaf::kStandObservationSize;
inline constexpr auto STAND_UP_TIME = std::chrono::seconds(3);
inline constexpr double PI = olaf::kPi;

inline constexpr auto HOMING_PERIOD = std::chrono::milliseconds(10);
inline constexpr auto HOMING_SETTLE_TIME = std::chrono::milliseconds(500);
inline constexpr auto HOMING_TIMEOUT = std::chrono::seconds(15);
inline constexpr int HOMING_STALL_COUNT = 10;
inline constexpr double HOMING_MAX_LEAD = 0.15;
inline constexpr double HOMING_VELOCITY_FILTER = 0.2;
inline constexpr double HOMING_ZERO_TOLERANCE = 0.03;
inline constexpr auto HOMING_ZERO_TIMEOUT = std::chrono::seconds(3);

inline constexpr const char* kPolicyJointNames[NUM_JOINTS] = {
    "left_hip_yaw",
    "right_hip_yaw",
    "left_hip_roll",
    "right_hip_roll",
    "left_hip_pitch",
    "right_hip_pitch",
    "left_knee",
    "right_knee",
    "left_ankle_pitch",
    "right_ankle_pitch",
    "left_ankle_roll",
    "right_ankle_roll",
};

template <std::size_t M>
std::array<double, M> read_array(const YAML::Node& node, const char* key) {
    const auto values = node[key].as<std::vector<double>>();
    if (values.size() != M) {
        throw std::runtime_error(std::string("[ArtiH1] robot yaml ") + key + " needs " + std::to_string(M) + " values.");
    }
    std::array<double, M> out{};
    std::copy(values.begin(), values.end(), out.begin());
    return out;
}

} // namespace arti_h1_detail
} // namespace robot

#endif // ARTI_H1_SRC_ARTI_H1_COMMON_HPP_
