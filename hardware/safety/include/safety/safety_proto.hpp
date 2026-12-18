#ifndef SAFETY_SAFETY_PROTO_HPP_
#define SAFETY_SAFETY_PROTO_HPP_

// Names and printers for the values the ESP32 safety board reports in ESP_STATUS. The values themselves are in
// humanoid-interfaces safety_frame/safety_codes.h, the one copy shared with the firmware.

#include <cstdint>
#include <string>

#include "safety_frame/frame.h"
#include "safety_frame/safety_codes.h"

namespace safety {

using SafetyState = ::safety_state_t;
using TripReason = ::trip_reason_t;
using ::ST_TRIPPED;
using ::ST_ARMING;
using ::ST_ARMED;
using ::ST_FAULT;
using ::TRIP_NONE;
using ::TRIP_RESET;
using ::TRIP_HB_TIMEOUT;
using ::TRIP_HOST_OFF;
using ::TRIP_CHAIN_OPEN;
using ::TRIP_ARM_FAIL;
using ::TRIP_SOFT_ESTOP;
using ::TRIP_FAULT;
using ::FAULT_WELD;
using ::FAULT_ADC;
using ::STOP_TOF_NEAR;
using ::STOP_TOF_FAULT;
using ::STOP_TOF_UNCAL;
using ::STOP_BATT_LOW;
using ::STOP_POWER_OFF;
using ::TOF_NONE_MM;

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
