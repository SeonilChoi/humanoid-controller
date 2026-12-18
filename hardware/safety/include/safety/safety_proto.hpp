#ifndef SAFETY_SAFETY_PROTO_HPP_
#define SAFETY_SAFETY_PROTO_HPP_

// Values the ESP32 safety board reports in ESP_STATUS, mirrored from humanoid-ws
// arti-h1:firmware/safety-esp32/lib/safety_core/safety_core.h. The firmware and this file must change together;
// bump PROTO_MAJOR in safety_frame/frame.h on any incompatible change.

#include <cstdint>
#include <string>

#include "safety_frame/frame.h"

namespace safety {

// safety_state_t
enum SafetyState : uint8_t {
    ST_TRIPPED = 0,   // coil off, waiting for a re-arm edge
    ST_ARMING = 1,    // coil on, waiting for motor voltage
    ST_ARMED = 2,     // coil on, motor voltage confirmed
    ST_FAULT = 3      // coil off until the ESP32 is reset
};

// trip_reason_t: why the coil is off
enum TripReason : uint8_t {
    TRIP_NONE = 0,
    TRIP_RESET = 1,        // ESP32 booted
    TRIP_HB_TIMEOUT = 2,   // host heartbeat lost or counter stuck
    TRIP_HOST_OFF = 3,     // host cleared the power request
    TRIP_CHAIN_OPEN = 4,   // motor voltage dropped: an e-stop or the wireless relay opened
    TRIP_ARM_FAIL = 5,     // coil on but motor voltage never came up
    TRIP_SOFT_ESTOP = 6,   // software e-stop: robot did not stand in time
    TRIP_FAULT = 7         // a latched fault
};

// FAULT_* bits, latched until the ESP32 is reset
constexpr uint16_t FAULT_WELD = 0x0001;   // motor voltage stayed up with the coil off
constexpr uint16_t FAULT_ADC = 0x0002;    // voltage readback failed

// STOP_* bits: requests to the host
constexpr uint8_t STOP_TOF_NEAR = 0x01;    // obstacle closer than tof_stop_mm: protective stop
constexpr uint8_t STOP_TOF_FAULT = 0x02;   // no recent ToF frame
constexpr uint8_t STOP_TOF_UNCAL = 0x04;   // no floor baseline: every return counts as an obstacle
constexpr uint8_t STOP_BATT_LOW = 0x08;    // motor voltage under v_low_mv while armed
constexpr uint8_t STOP_POWER_OFF = 0x10;   // coil is off: treat as emergency stop

constexpr uint16_t TOF_NONE_MM = 0xFFFF;   // tof_min_mm: nothing valid in range

inline const char* state_name(uint8_t s) {
    switch (s) {
    case ST_TRIPPED: return "TRIPPED";
    case ST_ARMING: return "ARMING";
    case ST_ARMED: return "ARMED";
    case ST_FAULT: return "FAULT";
    default: return "UNKNOWN";
    }
}

inline const char* trip_reason_name(uint8_t r) {
    switch (r) {
    case TRIP_NONE: return "none";
    case TRIP_RESET: return "ESP32 reset";
    case TRIP_HB_TIMEOUT: return "host heartbeat lost";
    case TRIP_HOST_OFF: return "host cleared the power request";
    case TRIP_CHAIN_OPEN: return "e-stop chain open";
    case TRIP_ARM_FAIL: return "motor voltage never came up";
    case TRIP_SOFT_ESTOP: return "software e-stop: no stand in time";
    case TRIP_FAULT: return "latched fault";
    default: return "unknown";
    }
}

inline std::string stop_flags_string(uint8_t f) {
    std::string s;
    const auto add = [&s](const char* name) {
        if (!s.empty()) s += '|';
        s += name;
    };
    if (f & STOP_TOF_NEAR) add("TOF_NEAR");
    if (f & STOP_TOF_FAULT) add("TOF_FAULT");
    if (f & STOP_TOF_UNCAL) add("TOF_UNCAL");
    if (f & STOP_BATT_LOW) add("BATT_LOW");
    if (f & STOP_POWER_OFF) add("POWER_OFF");
    return s.empty() ? std::string("-") : s;
}

inline std::string faults_string(uint16_t f) {
    std::string s;
    if (f & FAULT_WELD) s += "WELD";
    if (f & FAULT_ADC) s += s.empty() ? "ADC" : "|ADC";
    if (f & ~(FAULT_WELD | FAULT_ADC)) s += s.empty() ? "OTHER" : "|OTHER";
    return s.empty() ? std::string("-") : s;
}

// esp_reset_reason_t of ESP-IDF (ESP_HELLO reset_reason)
inline const char* reset_reason_name(uint8_t r) {
    switch (r) {
    case 0: return "unknown";
    case 1: return "power-on";
    case 2: return "external pin";
    case 3: return "software";
    case 4: return "panic";
    case 5: return "interrupt watchdog";
    case 6: return "task watchdog";
    case 7: return "other watchdog";
    case 8: return "deep sleep";
    case 9: return "brownout";
    case 10: return "SDIO";
    case 11: return "USB";
    case 12: return "JTAG";
    default: return "other";
    }
}

} // namespace safety

#endif // SAFETY_SAFETY_PROTO_HPP_
