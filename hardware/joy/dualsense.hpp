#ifndef JOY_PLAYSTATION_DUALSENSE_HPP_
#define JOY_PLAYSTATION_DUALSENSE_HPP_

#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <cstdint>

#include "hardware/joy/joy.hpp"
#include "hardware/joy/joy_interface.hpp"

namespace playstation {

class DualSense : public joy_interface::Joy {
public:
    explicit DualSense(const std::string& device, uint32_t period, const std::string& axis_layout)
    : joy_interface::Joy(device, period, axis_layout) {}

    virtual ~DualSense();

    void initialize() override;
    
    void update() override;

    void shutdown() override;

    void read(joy_interface::joy_data_t& data) override;

    bool connected() const override { return connected_.load(); }

private:
    joy_interface::joy_data_t data_;

    int fd_{-1};

    std::mutex mutex_;

    bool initialized_{false};

    std::atomic<bool> connected_{false};

    // Bluetooth drop: the device read fails, the fd is closed and the stick state cleared (zero command); update()
    // then retries opening the device every RECONNECT_PERIOD until the pad is back.
    void disconnect(int error);

    void try_reconnect();

    std::chrono::steady_clock::time_point next_open_{};
};

} // namespace playstation

#endif // JOY_PLAYSTATION_DUALSENSE_HPP_