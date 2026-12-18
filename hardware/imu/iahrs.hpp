#ifndef SENSOR_IMU_IAHRS_HPP_
#define SENSOR_IMU_IAHRS_HPP_

#include <mutex>
#include <chrono>
#include <string>
#include <cstdint>

#include "hardware/imu/imu.hpp"

namespace imu {

// iAHRS IMU over a USB serial port (ASCII request / response protocol, as in SeonilChoi/iahrs_driver_ros2).
// Each update() polls q (quaternion w, x, y, z), g (gyro, deg/s), a (acceleration, g) and every
// kTemperatureEvery updates t (temperature, deg C). The output uses the same units as XsensMti:
// orientation sensor to world (w, x, y, z), angular velocity rad/s, acceleration m/s^2 (gravity included),
// sensor axes x forward, y left, z up.
// One request takes about 3-4 ms at 115200 baud, so one update takes about 11 ms (about 85 Hz at most).
// A failed request keeps the last value, so a lost IMU looks stale to the robot (imu_stale_time).
// The port is opened again when it fails (for example after an unplug).
class Iahrs : public sensor_interface::Imu {
public:
    Iahrs(uint32_t period, const std::string& device, uint32_t baudrate)
    : sensor_interface::Imu(period, device, baudrate) {}

    ~Iahrs() override;

    void initialize() override;

    void update() override;

    void shutdown() override;

    void read(sensor_interface::imu_data_t& data) override;

private:
    bool open_port();

    void close_port();

    // Sends 'command' and parses the "<command>=v0,v1,..." reply into 'values'.
    // Returns the number of values, 0 on a wrong / empty reply, -1 on a port error.
    int send_recv(const char* command, double* values, int max_values);

    static constexpr int kTimeoutMs = 30;

    static constexpr uint32_t kTemperatureEvery = 100;

    static constexpr auto kReopenInterval = std::chrono::seconds(1);

    int fd_{-1};

    uint32_t update_count_{0};

    std::chrono::steady_clock::time_point last_open_try_{};

    sensor_interface::imu_data_t data_{};

    std::mutex mutex_;

    bool initialized_{false};
};

} // namespace imu

#endif // SENSOR_IMU_IAHRS_HPP_
