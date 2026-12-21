// Records several IMUs at once (the leg IMUs in sync mode, and any other IMU of the yaml) with the time each sample
// was read, and prints the rate, intervals and dropouts of each. Moves nothing: only the IMUs in the yaml are opened,
// and the sync-mode IMUs are only listened to.
//
// IMUs of type iahrs_stream are recorded sample by sample, with the IMU's own time. Other IMUs (for example the body
// IMU) are polled at 1 kHz and a row is written when the reading changes; they have no device time.
// Pass: every IMU delivered samples, at least --min-rate per second, with no gap longer than --max-gap.
//
// Usage (from build/):
//   ./tools/leg_imu_log ../config/hardware/iahrs_legs.yaml --min-rate HZ --max-gap S [--seconds S] [--out log.csv]
// CSV: host_time,index,device_time,ax,ay,az,gx,gy,gz,qw,qx,qy,qz (s, m/s^2, rad/s; device_time empty when unknown).
// Exit code: 0 pass, 1 fail, 2 error.

#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <map>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "hardware/imu/iahrs_stream.hpp"
#include "hardware/imu/imu.hpp"
#include "hardware/imu/sensor_interface.hpp"
#include "hardware/imu/sensor_manager.hpp"
#include "tools/stream_stats.hpp"

namespace {

using Clock = std::chrono::steady_clock;

volatile std::sig_atomic_t running = 1;
void on_sigint(int) { running = 0; }

double steady_seconds() { return std::chrono::duration<double>(Clock::now().time_since_epoch()).count(); }

struct Track {
    bool stream{false};
    bool seen{false};
    sensor_interface::imu_data_t last{};
    std::vector<double> host;
    std::vector<double> device;
};

bool same(const sensor_interface::imu_data_t& a, const sensor_interface::imu_data_t& b) {
    return std::memcmp(a.angular_velocity, b.angular_velocity, sizeof(a.angular_velocity)) == 0 &&
           std::memcmp(a.linear_acceleration, b.linear_acceleration, sizeof(a.linear_acceleration)) == 0 &&
           std::memcmp(a.orientation, b.orientation, sizeof(a.orientation)) == 0;
}

void write_row(std::FILE* out, double host, int index, bool has_device, double device, const double a[3],
               const double g[3], const double q[4]) {
    if (out == nullptr) return;
    std::fprintf(out, "%.6f,%d,", host, index);
    if (has_device) std::fprintf(out, "%.3f", device);
    std::fprintf(out, ",%.5f,%.5f,%.5f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n", a[0], a[1], a[2], g[0], g[1], g[2],
                 q[0], q[1], q[2], q[3]);
}

} // namespace

int main(int argc, char** argv) {
    std::string yaml;
    std::string out_path;
    double seconds = 30.0;
    double min_rate = -1.0;
    double max_gap = -1.0;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto value = [&]() -> const char* { return i + 1 < argc ? argv[++i] : nullptr; };
        const char* v = nullptr;
        if (arg == "--seconds" && (v = value())) {
            seconds = std::atof(v);
        } else if (arg == "--out" && (v = value())) {
            out_path = v;
        } else if (arg == "--min-rate" && (v = value())) {
            min_rate = std::atof(v);
        } else if (arg == "--max-gap" && (v = value())) {
            max_gap = std::atof(v);
        } else if (arg.rfind("--", 0) != 0 && yaml.empty()) {
            yaml = arg;
        } else {
            std::cerr << "unknown or incomplete argument: " << arg << std::endl;
            return 2;
        }
    }

    if (yaml.empty() || min_rate <= 0.0 || max_gap <= 0.0 || seconds <= 0.0) {
        std::cerr << "usage: leg_imu_log <sensor yaml> --min-rate HZ --max-gap S [--seconds S] [--out log.csv]"
                  << std::endl;
        return 2;
    }

    std::signal(SIGINT, on_sigint);

    try {
        sensor_manager::SensorManager sensors(yaml);

        std::map<int, Track> tracks;
        for (const uint8_t index : sensors.indices()) {
            if (!sensors.is<sensor_interface::Imu>(index)) continue;
            tracks[index].stream = sensors.is<imu::IahrsStream>(index);
        }
        if (tracks.empty()) throw std::runtime_error("no IMU in " + yaml);

        std::FILE* out = nullptr;
        if (!out_path.empty()) {
            out = std::fopen(out_path.c_str(), "w");
            if (out == nullptr) throw std::runtime_error("cannot write " + out_path);
            std::fprintf(out, "host_time,index,device_time,ax,ay,az,gx,gy,gz,qw,qx,qy,qz\n");
        }

        sensors.start();

        std::printf("recording %zu IMU(s) for %.0f s (Ctrl+C ends early)\n", tracks.size(), seconds);

        const double start = steady_seconds();
        std::vector<imu::IahrsStream::Stamped> batch;
        auto next = Clock::now();

        while (running && steady_seconds() - start < seconds) {
            next += std::chrono::milliseconds(1);
            std::this_thread::sleep_until(next);

            for (auto& [index, track] : tracks) {
                const uint8_t id = static_cast<uint8_t>(index);

                if (track.stream) {
                    auto& stream = sensors.sensor<imu::IahrsStream>(id);
                    batch.clear();
                    stream.drain(batch);

                    for (const auto& s : batch) {
                        const bool has_device = (s.sample.fields & imu::iahrs_sync::kTime) != 0;
                        track.host.push_back(s.host_time);
                        if (has_device) track.device.push_back(s.sample.device_time);
                        write_row(out, s.host_time, index, has_device, s.sample.device_time, s.sample.acceleration,
                                  s.sample.angular_velocity, s.sample.orientation);
                    }
                } else {
                    sensor_interface::imu_data_t data;
                    sensors.sensor<sensor_interface::Imu>(id).read(data);

                    if (track.seen && same(data, track.last)) continue;

                    const double now = steady_seconds();
                    if (track.seen) {
                        track.host.push_back(now);
                        write_row(out, now, index, false, 0.0, data.linear_acceleration, data.angular_velocity,
                                  data.orientation);
                    }
                    track.seen = true;
                    track.last = data;
                }
            }
        }

        sensors.stop();
        if (out != nullptr) std::fclose(out);

        bool pass = true;
        std::printf("%-5s %-7s %8s %9s %10s %10s %10s %6s %6s %9s %6s\n", "index", "kind", "samples", "rate Hz",
                    "dt p50 ms", "dt p99 ms", "gap max ms", "lost", "back", "clock", "bad");

        for (auto& [index, track] : tracks) {
            const timing::StreamReport r = timing::stream_report(track.host, track.device);
            unsigned long long bad = 0;
            unsigned long long dropped = 0;
            if (track.stream) {
                const auto c = sensors.sensor<imu::IahrsStream>(static_cast<uint8_t>(index)).counters();
                bad = c.bad_lines;
                dropped = c.dropped;
            }
            const bool ok = r.count >= 2 && r.rate >= min_rate && r.host_gap_max <= max_gap && dropped == 0;
            pass = pass && ok;
            std::printf("%-5d %-7s %8zu %9.1f %10.3f %10.3f %10.3f %6zu %6zu %9.5f %6llu  %s\n", index,
                        track.stream ? "stream" : "polled", r.count, r.rate, r.device_interval.p50 * 1e3,
                        r.device_interval.p99 * 1e3, r.host_gap_max * 1e3, r.lost, r.backwards, r.clock_ratio, bad,
                        ok ? "ok" : "FAIL");
            if (dropped != 0) std::printf("      index %d: %llu samples left the queue unread\n", index, dropped);
        }

        std::printf("limits: rate >= %.1f Hz, gap <= %.1f ms\n", min_rate, max_gap * 1e3);
        std::printf("%s\n", pass ? "PASS" : "FAIL");
        return pass ? 0 : 1;
    } catch (const std::exception& e) {
        std::cerr << "[leg_imu_log] " << e.what() << std::endl;
        return 2;
    }
}
