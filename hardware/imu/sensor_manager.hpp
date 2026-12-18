#ifndef SENSOR_SENSOR_MANAGER_HPP_
#define SENSOR_SENSOR_MANAGER_HPP_

#include <string>
#include <atomic>
#include <memory>
#include <thread>
#include <vector>
#include <cstdint>
#include <stdexcept>
#include <unordered_map>

#include "hardware/imu/sensor.hpp"

namespace sensor_manager {

class SensorManager {
public:
    explicit SensorManager(const std::string& config_file);

    virtual ~SensorManager();

    void start();

    void stop();

    // Indices of all configured sensors, ascending.
    std::vector<uint8_t> indices() const;

    // True if sensor 'index' exists and is a T (for example sensor_interface::Imu).
    template<typename T>
    bool is(uint8_t index) const {
        auto it = sensors_.find(index);

        return it != sensors_.end() && dynamic_cast<const T*>(it->second.get()) != nullptr;
    }

    template<typename T>
    T& sensor(uint8_t index) {
        auto it = sensors_.find(index);

	if (it == sensors_.end()) throw std::runtime_error("[SensorManager::sensor] Sensor not found.");

        auto* sensor = dynamic_cast<T*>(it->second.get());

        if (sensor == nullptr) throw std::runtime_error("[SensorManager::sensor] Sensor null.");

        return *sensor;
    }

private:
    void load(const std::string& config_file);

    void run(uint8_t index);

    std::atomic<bool> running_{false};

    std::unordered_map<uint8_t, std::unique_ptr<sensor_interface::Sensor>> sensors_;

    std::unordered_map<uint8_t, std::thread> threads_;
};

} // namespace sensor_manager

#endif // SENSOR_SENSOR_MANAGER_HPP_
