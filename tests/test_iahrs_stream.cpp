// Host-only test of hardware/imu/iahrs_stream.cpp against a pseudo terminal that plays the IMU (Linux).

#include <chrono>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <fcntl.h>
#include <stdlib.h>
#include <unistd.h>

#include "hardware/imu/iahrs_stream.hpp"
#include "tests/check.hpp"

namespace {

struct FakeImu {
    int master{-1};
    std::string device;

    FakeImu() {
        master = posix_openpt(O_RDWR | O_NOCTTY);
        if (master < 0 || grantpt(master) != 0 || unlockpt(master) != 0) throw std::runtime_error("no pty");
        device = ptsname(master);
    }

    ~FakeImu() {
        if (master >= 0) ::close(master);
    }

    void send(const std::string& text) {
        if (::write(master, text.data(), text.size()) != static_cast<ssize_t>(text.size())) {
            throw std::runtime_error("pty write");
        }
    }
};

std::string line(int ms, double az_g, double gx_dps) {
    char buffer[128];
    std::snprintf(buffer, sizeof(buffer), "%d,0.0,0.0,%.3f,%.3f,0.0,0.0,1.0,0.0,0.0,0.0\r\n", ms, az_g, gx_dps);
    return buffer;
}

void settle() { std::this_thread::sleep_for(std::chrono::milliseconds(30)); }

void test_rejects_bad_mask() {
    bool threw = false;
    try {
        imu::IahrsStream s(2000, "/dev/null", 115200, 0x081);   // no acceleration / angular velocity
    } catch (const std::runtime_error&) {
        threw = true;
    }
    CHECK(threw);
}

void test_no_data_fails_initialize() {
    FakeImu fake;
    imu::IahrsStream stream(2000, fake.device, 115200, 0x8D);
    bool threw = false;
    try {
        stream.initialize();
    } catch (const std::runtime_error&) {
        threw = true;
    }
    CHECK(threw);
}

void test_reads_lines() {
    FakeImu fake;
    imu::IahrsStream stream(2000, fake.device, 115200, 0x8D);

    std::thread feeder([&]() {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        fake.send(line(1000, 1.0, 0.0));
    });
    stream.initialize();
    feeder.join();

    std::vector<imu::IahrsStream::Stamped> samples;
    stream.drain(samples);
    CHECK_EQ(samples.size(), 1u);

    // two whole lines, garbage, a reply to a request, and a line cut in two reads
    fake.send(line(1005, 1.0, 90.0) + line(1010, 1.0, 90.0) + "garbage\r\n" + "q=1,0,0,0\r\n" + "1015,0.0,0.0,");
    settle();
    stream.update();
    fake.send("2.000,180.000,0.0,0.0,1.0,0.0,0.0,0.0\r\n");
    settle();
    stream.update();

    samples.clear();
    stream.drain(samples);
    CHECK_EQ(samples.size(), 3u);
    if (samples.size() == 3) {
        CHECK(std::abs(samples[0].sample.device_time - 1.005) < 1e-9);
        CHECK(std::abs(samples[2].sample.device_time - 1.015) < 1e-9);
        CHECK(samples[2].host_time >= samples[0].host_time);
        CHECK(samples[0].host_time > 0.0);
    }

    sensor_interface::imu_data_t data;
    stream.read(data);
    CHECK(std::abs(data.linear_acceleration[2] - 2.0 * 9.80665) < 1e-6);
    CHECK(std::abs(data.angular_velocity[0] - 3.14159265358979323846) < 1e-6);
    CHECK(std::abs(data.orientation[0] - 1.0) < 1e-9);

    const imu::IahrsStream::Counters c = stream.counters();
    CHECK_EQ(c.samples, 4u);
    CHECK_EQ(c.bad_lines, 2u);
    CHECK_EQ(c.dropped, 0u);

    // nothing new: no sample, the last reading stays
    stream.update();
    samples.clear();
    stream.drain(samples);
    CHECK_EQ(samples.size(), 0u);
}

} // namespace

int main() {
    test_rejects_bad_mask();
    test_no_data_fails_initialize();
    test_reads_lines();
    return test::result("test_iahrs_stream");
}
