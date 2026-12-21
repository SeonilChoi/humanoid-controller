#include <chrono>
#include <algorithm>
#include <thread>
#include <iostream>
#include <stdexcept>

#include <yaml-cpp/yaml.h>

#include "hardware/imu/sensor_manager.hpp"
#include "hardware/imu/xsens_mti.hpp"
#include "hardware/imu/iahrs.hpp"
#include "hardware/imu/iahrs_stream.hpp"

sensor_manager::SensorManager::SensorManager(const std::string& config_file) {
    load(config_file);
}

sensor_manager::SensorManager::~SensorManager() {
    stop();
}

void sensor_manager::SensorManager::start() {
    if (running_.load()) return;

    running_.store(true);

    for (auto& [index, sensor] : sensors_) {
        threads_.emplace(index, std::thread(&SensorManager::run, this, index));
    }
}

void sensor_manager::SensorManager::stop() {
    if (!running_.load() && threads_.empty()) return;

    running_.store(false);

    for (auto& [index, thread] : threads_) {
        if (thread.joinable()) {
            thread.join();
        }
    }

    threads_.clear();

    for (auto& [index, sensor] : sensors_) {
        try {
            sensor->shutdown();
        } catch (const std::exception& e) {
            std::cerr << "[SensorManager::stop] " << e.what() << std::endl;
        }
    }
}

void sensor_manager::SensorManager::load(const std::string& config_file) {
    YAML::Node root = YAML::LoadFile(config_file);
    if (!root) throw std::runtime_error("[SensorManager::load] Failed to load configuration file: " + config_file);

    YAML::Node sensors = root["sensors"];
    if (!sensors || !sensors.IsSequence()) throw std::runtime_error("[SensorManager::load] Invalied sensors configuration");

    for (const auto& s : sensors) {
        const unsigned int idx = s["index"].as<unsigned int>();
	const uint8_t sensor_index = static_cast<uint8_t>(idx);

        if (sensors_.find(sensor_index) != sensors_.end()) {
            throw std::runtime_error("[SensorManager::load] Duplicate sensor index found: " + std::to_string(sensor_index));
        }

        const std::string sensor = s["sensor"].as<std::string>();
        const std::string type = s["type"].as<std::string>();
        const std::string device = s["device"].as<std::string>();
        const uint32_t baudrate = s["baudrate"].as<uint32_t>();
        const uint32_t period = s["period"].as<uint32_t>();

        if (sensor == "imu") {
            if (type == "xsens_mti") {
                sensors_[sensor_index] = std::make_unique<imu::XsensMti>(period, device, baudrate);
	    } else if (type == "iahrs") {
                sensors_[sensor_index] = std::make_unique<imu::Iahrs>(period, device, baudrate);
            } else if (type == "iahrs_stream") {
                // Sync mode (listen only); 'sync_data' is the data mask the IMU was set to send.
                if (!s["sync_data"]) throw std::runtime_error("[SensorManager::load] iahrs_stream needs sync_data.");

                sensors_[sensor_index] = std::make_unique<imu::IahrsStream>(period, device, baudrate,
                                                                            s["sync_data"].as<uint32_t>());
            }
        }

        if (sensors_.find(sensor_index) == sensors_.end()) {
            throw std::runtime_error("[SensorManager::load] Unknown sensor '" + sensor + "' of type '" + type + "'.");
        }

        try {
            sensors_[sensor_index]->initialize();
        } catch (const std::exception& e) {
            throw std::runtime_error("[SensorManager::load] Sensor " + std::to_string(sensor_index) + " (" + type +
                                     ", " + device + "): " + e.what());
        }
    }
}

std::vector<uint8_t> sensor_manager::SensorManager::indices() const {
    std::vector<uint8_t> result;

    for (const auto& [index, sensor] : sensors_) result.push_back(index);

    std::sort(result.begin(), result.end());

    return result;
}

void sensor_manager::SensorManager::run(const uint8_t index) {
    try{
        auto& sensor = *sensors_.at(index);

        const auto cycle = std::chrono::microseconds(sensor.period());
        auto next_wakeup = std::chrono::steady_clock::now();

        while (running_.load()) {
            next_wakeup += cycle;
            std::this_thread::sleep_until(next_wakeup);

            sensor.update();

            const auto now = std::chrono::steady_clock::now();
            if (next_wakeup < now - cycle) next_wakeup = now;
        }

    } catch (const std::exception& e) {
        // Only this sensor stops; its data goes stale (the robot detects that), the other sensors keep running.
        std::cerr << "[SensorManager::run] Sensor " << static_cast<int>(index) << ": " << e.what() << std::endl;
    }
}
