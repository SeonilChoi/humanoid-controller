#ifndef MOTOR_CORE_MOTOR_MASTER_HPP_
#define MOTOR_CORE_MOTOR_MASTER_HPP_

#include <memory>
#include <cstddef>
#include <cstdint>
#include <unordered_map>

#include "hardware/motor/motor_driver.hpp"

namespace motor_interface {

class MotorMaster {
public:
    explicit MotorMaster(const uint32_t period)
    : period_(period) {}

    virtual ~MotorMaster() = default;

    void set_zero_offset(const motor_state_t* status) {
        for (const auto& [id, driver] : drivers_) {
            driver->set_zero_offset(status[id - 1].position);
        }
    }

    void set_zero_offset(uint8_t id, double zero_offset) {
        drivers_.at(id)->set_zero_offset(zero_offset);
    }
    
    virtual void add_motor(uint8_t id, double gear_ratio, int8_t axis, uint32_t pulse_per_revolution, double min, double max) = 0;

    virtual void initialize() = 0;

    virtual void shutdown() = 0;

    virtual void update(const motor_command_t* commands, motor_state_t* status) = 0;

    // true while at least one motor of this master has missed too many replies in a row (link lost, the master keeps
    // sending the last command and retrying instead of stopping)
    virtual bool comm_lost() const { return false; }

    uint32_t period() const { return period_; }

    const uint8_t* ids() const { return ids_; }

    uint8_t n_ids() const { return n_ids_; }

protected:
    const uint32_t period_;

    std::unordered_map<uint8_t, std::unique_ptr<MotorDriver>> drivers_;

    uint8_t ids_[MAX_MOTORS]{};

    uint8_t n_ids_{0};
};

} // namespace motor_interface

#endif // MOTOR_CORE_MOTOR_MASTER_HPP_