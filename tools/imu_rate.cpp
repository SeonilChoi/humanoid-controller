// IMU sample rate and dropouts. Moves nothing: only the IMUs in the sensor yaml are opened.
//
// Polls every IMU at 1 kHz for a while and counts a new sample whenever the reading changes. Per IMU it prints the
// rate of new samples and the longest time without one.
// Pass: every IMU delivered samples and its longest gap is shorter than policy.imu_stale_time of the robot yaml (the
// controller's "IMU lost" limit, a protective stop).
// Axes and signs are a separate check, by eye, with imu_check.
//
// Usage (from build/):
//   ./tools/imu_rate ../config/arti_h1/sensor.yaml ../config/arti_h1/robot_olaf.yaml [--seconds S]
// Exit code: 0 pass, 1 fail, 2 error.

#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "hardware/imu/imu.hpp"
#include "hardware/imu/sensor_interface.hpp"
#include "hardware/imu/sensor_manager.hpp"
#include "tools/timing_stats.hpp"

namespace {

using Clock = std::chrono::steady_clock;

volatile std::sig_atomic_t running = 1;
void on_sigint(int) { running = 0; }

struct Track {
    uint8_t index{};
    bool seen{false};
    sensor_interface::imu_data_t last{};
    Clock::time_point last_change{};
    std::vector<double> gaps;   // s between consecutive new samples
};

bool same(const sensor_interface::imu_data_t& a, const sensor_interface::imu_data_t& b) {
    return std::memcmp(a.orientation, b.orientation, sizeof(a.orientation)) == 0 &&
           std::memcmp(a.angular_velocity, b.angular_velocity, sizeof(a.angular_velocity)) == 0 &&
           std::memcmp(a.linear_acceleration, b.linear_acceleration, sizeof(a.linear_acceleration)) == 0;
}

}  // namespace

int main(int argc, char* argv[]) {
    try {
        if (argc < 3) {
            std::cerr << "Usage: " << argv[0] << " <imu yaml> <robot yaml> [--seconds S]" << std::endl;
            return 2;
        }
        double seconds = 60.0;
        for (int i = 3; i < argc; ++i) {
            const std::string a = argv[i];
            if (a == "--seconds" && i + 1 < argc) seconds = std::stod(argv[++i]);
            else throw std::runtime_error("unknown option " + a);
        }
        const double stale = YAML::LoadFile(argv[2])["policy"]["imu_stale_time"].as<double>();

        std::signal(SIGINT, on_sigint);
        sensor_manager::SensorManager sensor_manager(argv[1]);
        sensor_manager.start();

        std::vector<Track> tracks;
        for (const uint8_t index : sensor_manager.indices()) {
            if (!sensor_manager.is<sensor_interface::Imu>(index)) continue;
            Track t;
            t.index = index;
            tracks.push_back(t);
        }
        std::printf("imu_rate: %zu IMU(s), %.0f s, gap limit %.0f ms (policy.imu_stale_time)\n", tracks.size(), seconds,
                    stale * 1e3);

        const auto start = Clock::now();
        const auto end = start + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(seconds));
        auto next = start;
        sensor_interface::imu_data_t data{};
        while (running && next < end) {
            std::this_thread::sleep_until(next);
            const auto now = Clock::now();
            for (Track& t : tracks) {
                sensor_manager.sensor<sensor_interface::Imu>(t.index).read(data);
                if (!t.seen) {
                    // the first reading that is not all zero starts the count
                    const sensor_interface::imu_data_t zero{};
                    if (same(data, zero)) continue;
                    t.seen = true;
                } else if (same(data, t.last)) {
                    continue;
                } else {
                    t.gaps.push_back(std::chrono::duration<double>(now - t.last_change).count());
                }
                t.last = data;
                t.last_change = now;
            }
            next += std::chrono::milliseconds(1);
        }
        const auto stop = Clock::now();
        const double elapsed = std::chrono::duration<double>(stop - start).count();
        sensor_manager.stop();

        std::printf("\n%-5s %9s %9s %11s %11s %11s  %s\n", "imu", "samples", "rate_hz", "gap_p99_ms", "gap_max_ms",
                    "tail_ms", "result");
        bool pass = running != 0 && !tracks.empty();
        for (Track& t : tracks) {
            // time since the last new sample counts as a gap too (a sensor that died mid-run)
            const double tail = t.seen ? std::chrono::duration<double>(stop - t.last_change).count() : elapsed;
            const timing::Summary g = timing::summarize(t.gaps);
            const double longest = g.max > tail ? g.max : tail;
            const bool ok = t.seen && !t.gaps.empty() && longest < stale;
            pass = pass && ok;
            std::printf("%-5u %9zu %9.1f %11.2f %11.2f %11.2f  %s\n", t.index, t.gaps.size(),
                        static_cast<double>(t.gaps.size()) / elapsed, g.p99 * 1e3, g.max * 1e3, tail * 1e3,
                        ok ? "PASS" : "FAIL");
        }
        if (!running) std::printf("stopped by Ctrl-C before %.0f s: no result\n", seconds);
        std::printf("%s: longest time without a new sample %s %.0f ms\n", pass ? "PASS" : "FAIL",
                    pass ? "is under" : "is not under", stale * 1e3);
        return pass ? 0 : 1;
    } catch (const std::exception& e) {
        std::cerr << "[imu_rate] " << e.what() << std::endl;
        return 2;
    }
}
