#ifndef SENSOR_IMU_IAHRS_STREAM_HPP_
#define SENSOR_IMU_IAHRS_STREAM_HPP_

#include <chrono>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

#include "hardware/imu/imu.hpp"
#include "hardware/imu/iahrs_sync.hpp"

namespace imu {

// iAHRS IMU in its "sync data" mode: the IMU sends a line every period and this class only listens. It never
// writes to the port, so it changes no setting of the IMU; turning the mode on (output port, period, data mask,
// baud rate; stored in the IMU) is a separate, asked-for step with tools/iahrs_setup.
// Use it for recording and offline checks (leg IMUs). The request / response driver (Iahrs, type 'iahrs') is
// unchanged; one IMU runs one of the two, because a request pauses its sync output for seconds.
//
// update() takes everything the port has, keeps the newest sample for read() and queues every sample with the
// host time it was read at for drain(). 'period' is how often update() runs, not the IMU's output period: set it
// a few times shorter than the output period. A lost IMU delivers no new sample (stale for the reader); the port
// is opened again when it fails.
class IahrsStream : public sensor_interface::Imu {
public:
    struct Stamped {
        double host_time{0.0};           // s, steady clock, when the line was read (lines of one read share it)
        iahrs_sync::Sample sample;
    };

    struct Counters {
        uint64_t samples{0};             // parsed lines
        uint64_t bad_lines{0};           // lines that did not match the data mask
        uint64_t dropped{0};             // samples pushed out of a full queue before drain()
        uint64_t reopened{0};
    };

    // sync_data: the 'sd' mask the IMU was set to (iahrs_sync::Field bits). It needs acceleration and angular
    // velocity (0x004 | 0x008); time (0x001) and quaternion (0x080) are optional.
    IahrsStream(uint32_t period, const std::string& device, uint32_t baudrate, uint32_t sync_data);

    ~IahrsStream() override;

    void initialize() override;

    void update() override;

    void shutdown() override;

    void read(sensor_interface::imu_data_t& data) override;

    // Moves the queued samples to the end of 'out' (oldest first).
    void drain(std::vector<Stamped>& out);

    Counters counters();

    uint32_t sync_data() const { return sync_data_; }

private:
    bool open_port();

    void close_port();

    // Reads what the port has into the queue. Returns the number of samples, -1 on a port error.
    int poll_port(int timeout_ms);

    static constexpr std::size_t kQueueLimit = 8192;

    static constexpr int kFirstSampleTimeoutMs = 1500;

    static constexpr auto kReopenInterval = std::chrono::seconds(1);

    const uint32_t sync_data_;

    int fd_{-1};

    std::chrono::steady_clock::time_point last_open_try_{};

    iahrs_sync::LineSplitter splitter_;

    std::vector<std::string> lines_;

    std::mutex mutex_;

    sensor_interface::imu_data_t data_{};

    std::deque<Stamped> queue_;

    Counters counters_{};

    bool initialized_{false};
};

} // namespace imu

#endif // SENSOR_IMU_IAHRS_STREAM_HPP_
