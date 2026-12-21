#ifndef SENSOR_IMU_IAHRS_SYNC_HPP_
#define SENSOR_IMU_IAHRS_SYNC_HPP_

// The iAHRS "sync data" output: the IMU sends one ASCII line of comma-separated values every period, without a
// request. Which values a line holds is the 'sd' bit mask set on the IMU; they come in bit order.
// Pure (no port, no clock), so tests/test_iahrs_sync.cpp checks it on any PC.
//
// From the vendor manual of the V1 hardware (firmware 1.x); not yet checked against a real unit:
//   bit    data                                   values  unit on the wire
//   0x001  time since power-on                    1       ms
//   0x002  temperature                            1       deg C
//   0x004  acceleration, sensor frame             3       g
//   0x008  angular velocity, sensor frame         3       deg/s
//   0x010  magnetic field                         3       uT
//   0x020  acceleration without gravity, global   3       m/s^2 (the manual's help text says g: measure it)
//   0x040  Euler angles                           3       deg
//   0x080  quaternion w, x, y, z                  4
//   0x100  velocity, global                       3       m/s
//   0x200  position, global                       3       m
//   0x400  FFT frequency and magnitude            6
// Sample uses the units of the other IMU drivers: s, rad, rad/s, m/s^2 (gravity included in 'acceleration').

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <string>
#include <vector>

namespace imu {
namespace iahrs_sync {

enum Field : uint32_t {
    kTime = 0x001,
    kTemperature = 0x002,
    kAcceleration = 0x004,
    kAngularVelocity = 0x008,
    kMagneticField = 0x010,
    kLinearAcceleration = 0x020,
    kEuler = 0x040,
    kQuaternion = 0x080,
    kVelocity = 0x100,
    kPosition = 0x200,
    kFft = 0x400,
};

constexpr uint32_t kKnownFields = 0x7FF;
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
constexpr double kStandardGravity = 9.80665;

struct Sample {
    uint32_t fields{0};              // which members below were in the line
    double device_time{0.0};         // s since the IMU powered on
    double temperature{0.0};         // deg C
    double acceleration[3]{};        // m/s^2, sensor frame, gravity included
    double angular_velocity[3]{};    // rad/s, sensor frame
    double magnetic_field[3]{};      // uT
    double linear_acceleration[3]{}; // as sent (see the table above)
    double euler[3]{};               // rad
    double orientation[4]{};         // w, x, y, z (normalized)
    double velocity[3]{};            // m/s
    double position[3]{};            // m
    double fft[6]{};
};

// Number of values in a line for this mask; -1 for a mask with no or unknown bits.
inline int value_count(uint32_t fields) {
    if (fields == 0 || (fields & ~kKnownFields) != 0) return -1;
    static const int counts[11] = {1, 1, 3, 3, 3, 3, 3, 4, 3, 3, 6};
    int n = 0;
    for (int bit = 0; bit < 11; ++bit) {
        if (fields & (1u << bit)) n += counts[bit];
    }
    return n;
}

// Parses one line (without its line end) that must hold exactly the values of 'fields'. A "name=" prefix is
// skipped. False on a wrong number of values, a non-number, a non-finite value or a zero quaternion.
inline bool parse_line(const std::string& line, uint32_t fields, Sample& out) {
    const int expected = value_count(fields);
    if (expected < 0) return false;

    const char* p = line.c_str();
    const std::size_t equals = line.find('=');
    if (equals != std::string::npos) p += equals + 1;

    double v[32];
    int count = 0;
    while (true) {
        char* end = nullptr;
        const double value = std::strtod(p, &end);
        if (end == p || !std::isfinite(value)) return false;
        if (count >= expected) return false;
        v[count++] = value;
        p = end;
        while (*p == ' ') ++p;
        if (*p == ',') {
            ++p;
            continue;
        }
        break;
    }
    while (*p == ' ' || *p == '\r') ++p;
    if (*p != '\0' || count != expected) return false;

    Sample s;
    s.fields = fields;
    int i = 0;
    if (fields & kTime) s.device_time = v[i++] * 1e-3;
    if (fields & kTemperature) s.temperature = v[i++];
    if (fields & kAcceleration) for (int k = 0; k < 3; ++k) s.acceleration[k] = v[i++] * kStandardGravity;
    if (fields & kAngularVelocity) for (int k = 0; k < 3; ++k) s.angular_velocity[k] = v[i++] * kDegToRad;
    if (fields & kMagneticField) for (int k = 0; k < 3; ++k) s.magnetic_field[k] = v[i++];
    if (fields & kLinearAcceleration) for (int k = 0; k < 3; ++k) s.linear_acceleration[k] = v[i++];
    if (fields & kEuler) for (int k = 0; k < 3; ++k) s.euler[k] = v[i++] * kDegToRad;
    if (fields & kQuaternion) {
        double norm = 0.0;
        for (int k = 0; k < 4; ++k) norm += v[i + k] * v[i + k];
        norm = std::sqrt(norm);
        if (norm < 0.5) return false;
        for (int k = 0; k < 4; ++k) s.orientation[k] = v[i++] / norm;
    }
    if (fields & kVelocity) for (int k = 0; k < 3; ++k) s.velocity[k] = v[i++];
    if (fields & kPosition) for (int k = 0; k < 3; ++k) s.position[k] = v[i++];
    if (fields & kFft) for (int k = 0; k < 6; ++k) s.fft[k] = v[i++];

    out = s;
    return true;
}

// Cuts a byte stream into lines. A line longer than max_length is dropped whole (counted in overflows()).
class LineSplitter {
public:
    explicit LineSplitter(std::size_t max_length = 512) : max_length_(max_length) {}

    // Appends the complete lines found in data to 'lines' (without '\n' and '\r'; empty lines are skipped).
    void feed(const char* data, std::size_t size, std::vector<std::string>& lines) {
        for (std::size_t i = 0; i < size; ++i) {
            const char c = data[i];
            if (c == '\n') {
                if (!dropping_ && !current_.empty()) lines.push_back(current_);
                current_.clear();
                dropping_ = false;
            } else if (c == '\r') {
                continue;
            } else if (!dropping_) {
                if (current_.size() >= max_length_) {
                    current_.clear();
                    dropping_ = true;
                    ++overflows_;
                } else {
                    current_.push_back(c);
                }
            }
        }
    }

    // Forgets a partial line (after the port was opened again).
    void reset() {
        current_.clear();
        dropping_ = false;
    }

    std::size_t overflows() const { return overflows_; }

private:
    std::size_t max_length_;
    std::string current_;
    bool dropping_{false};
    std::size_t overflows_{0};
};

} // namespace iahrs_sync
} // namespace imu

#endif // SENSOR_IMU_IAHRS_SYNC_HPP_
