#include <thread>
#include <chrono>
#include <cstdio>
#include <csignal>
#include <iostream>

#include "hardware/imu/sensor_manager.hpp"
#include "hardware/imu/imu.hpp"
#include "hardware/imu/sensor_interface.hpp"

namespace {
volatile std::sig_atomic_t running = 1;
void on_sigint(int) { running = 0; }
}

// Reads every IMU in the sensor config (any type, any number) and prints one line per IMU at 10 Hz.
int main(int argc, char* argv[])
{
    if (argc < 2) {
        std::cerr << "Usage: " << argv[0] << " <imu yaml>   (e.g. ../config/hardware/xsens_mti.yaml)" << std::endl;
        return 1;
    }

    std::signal(SIGINT, on_sigint);

    sensor_manager::SensorManager sensor_manager(argv[1]);

    sensor_manager.start();

    std::vector<uint8_t> imus;
    for (const uint8_t index : sensor_manager.indices()) {
        if (sensor_manager.is<sensor_interface::Imu>(index)) imus.push_back(index);
    }

    std::cout << imus.size() << " IMU(s): orientation w x y z | gyro rad/s | accel m/s^2 | temperature C" << std::endl;

    sensor_interface::imu_data_t data{};

    while (running) {
        for (const uint8_t index : imus) {
            sensor_manager.sensor<sensor_interface::Imu>(index).read(data);

            std::printf("[%u] q %+.4f %+.4f %+.4f %+.4f | w %+.3f %+.3f %+.3f | a %+.3f %+.3f %+.3f | %.1f\n",
                        index, data.orientation[0], data.orientation[1], data.orientation[2], data.orientation[3],
                        data.angular_velocity[0], data.angular_velocity[1], data.angular_velocity[2],
                        data.linear_acceleration[0], data.linear_acceleration[1], data.linear_acceleration[2],
                        data.temperature);
        }

        std::printf("\n");
        std::fflush(stdout);

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    sensor_manager.stop();

    return 0;
}
