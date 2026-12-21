#ifndef SAFETY_SAFETY_LOGIC_HPP_
#define SAFETY_SAFETY_LOGIC_HPP_

// Host-side rules of the ESP32 safety link, without any I/O, so the PC tests (hardware/safety/tests/test_safety_logic.cpp) run them
// unchanged. Times are steady-clock milliseconds supplied by the caller.

#include <atomic>
#include <cstdint>
#include <limits>

#include "safety_frame/frame.h"
#include "hardware/safety/safety_proto.hpp"

namespace safety {

// HOST_CMD counter. The controller's main loop calls feed() every tick; the serial thread calls next() once per
// HOST_CMD frame. The counter only advances while the main loop fed within loop_timeout_ms, so a hung control loop
// freezes it even though the serial thread keeps sending, and the ESP32 trips on the stuck counter.
class HeartbeatCounter {
public:
    explicit HeartbeatCounter(int64_t loop_timeout_ms = 60) : loop_timeout_ms_(loop_timeout_ms) {}

    void set_loop_timeout_ms(int64_t ms) { loop_timeout_ms_ = ms; }

    // main loop
    void feed(int64_t now_ms) { last_feed_ms_.store(now_ms); }

    bool loop_alive(int64_t now_ms) const {
        const int64_t last = last_feed_ms_.load();
        return last != kNever && now_ms - last >= 0 && now_ms - last <= loop_timeout_ms_;
    }

    // serial thread, once per frame: the counter to send
    uint32_t next(int64_t now_ms) {
        if (loop_alive(now_ms)) ++counter_;
        return counter_;
    }

    uint32_t value() const { return counter_; }

private:
    static constexpr int64_t kNever = std::numeric_limits<int64_t>::min();

    int64_t loop_timeout_ms_;

    std::atomic<int64_t> last_feed_ms_{kNever};

    uint32_t counter_{0};
};

// A button combination that must be held for hold_ms. update() returns true once per press, when the hold time is
// reached; the combination must be released completely before it can fire again.
class ComboHold {
public:
    explicit ComboHold(int64_t hold_ms = 1000) : hold_ms_(hold_ms) {}

    void set_hold_ms(int64_t ms) { hold_ms_ = ms; }

    bool update(bool pressed, int64_t now_ms) {
        if (!pressed) {
            pressing_ = false;
            fired_ = false;
            return false;
        }
        if (!pressing_) {
            pressing_ = true;
            since_ms_ = now_ms;
        }
        if (!fired_ && now_ms - since_ms_ >= hold_ms_) {
            fired_ = true;
            return true;
        }
        return false;
    }

    bool pressing() const { return pressing_; }

private:
    int64_t hold_ms_;

    bool pressing_{false};

    bool fired_{false};

    int64_t since_ms_{0};
};

// A one-shot request sent as a flag that stays set for pulse_ms, so one lost frame cannot hide the rising edge the
// ESP32 looks for (CMD_TOF_CAL).
class FlagPulse {
public:
    explicit FlagPulse(int64_t pulse_ms = 200) : pulse_ms_(pulse_ms) {}

    void set_pulse_ms(int64_t ms) { pulse_ms_ = ms; }

    void trigger(int64_t now_ms) {
        start_ms_ = now_ms;
        armed_ = true;
    }

    bool active(int64_t now_ms) const { return armed_ && now_ms - start_ms_ >= 0 && now_ms - start_ms_ < pulse_ms_; }

private:
    int64_t pulse_ms_;

    int64_t start_ms_{0};

    bool armed_{false};
};

// What the host knows about the ESP32.
struct LinkView {
    bool port_open{false};
    bool hello_seen{false};     // an ESP_HELLO arrived since the port was (re)opened
    bool compatible{false};     // that hello has our PROTO_MAJOR
    esp_hello_t hello{};
    bool have_status{false};
    int64_t status_age_ms{std::numeric_limits<int64_t>::max()};
    esp_status_t status{};
    uint32_t crc_errors{0};
};

// Healthy = compatible hello and an ESP_STATUS younger than status_timeout_ms (200 ms: link lost after that).
inline bool link_healthy(const LinkView& v, int64_t status_timeout_ms) {
    return v.compatible && v.have_status && v.status_age_ms >= 0 && v.status_age_ms <= status_timeout_ms;
}

// HOST_CMD flags. Motor power is never requested over an incompatible (or not yet identified) link.
inline uint8_t host_flags(bool compatible, bool power_req, bool tof_cal) {
    uint8_t f = 0;
    if (compatible && power_req) f |= CMD_POWER_REQ;
    if (tof_cal) f |= CMD_TOF_CAL;
    return f;
}

// Why a re-arm request must not be sent now, or nullptr if it may. The ESP32 re-arms only from TRIPPED, so a
// request in any other state is refused here too (it would do nothing, or hide a latched fault).
inline const char* rearm_refusal(const LinkView& v, bool healthy, bool host_estop_latched) {
    if (host_estop_latched) return "emergency stop latched in this run: restart the controller";
    if (v.hello_seen && !v.compatible) return "safety link incompatible";
    if (!healthy) return "safety link not healthy";
    if (v.status.faults != 0) return "latched ESP32 fault (needs an ESP32 reset and inspection)";
    if (v.status.state == ST_FAULT) return "ESP32 in FAULT";
    if (v.status.state != ST_TRIPPED) return "already armed";
    return nullptr;
}

// rearm_seq: a u8 that advances once per accepted re-arm request. The ESP32 takes the first value after a
// (re)connect as its baseline, so a fresh host or a reset ESP32 never re-arms by itself.
class RearmSequencer {
public:
    // true if accepted; *why gets the reason when refused
    bool request(const LinkView& v, bool healthy, bool host_estop_latched, const char** why = nullptr) {
        const char* r = rearm_refusal(v, healthy, host_estop_latched);
        if (why) *why = r;
        if (r) return false;
        ++seq_;
        return true;
    }

    uint8_t seq() const { return seq_; }

private:
    uint8_t seq_{0};
};

// The controller's reaction to the last ESP_STATUS.
struct Reaction {
    bool estop{false};             // motor power assumed off: policies stop, nothing may move the robot
    const char* estop_reason{nullptr};
    bool protective_stop{false};   // walking must end now: switch to stand (ignored while standing)
    bool block_walk{false};        // the protective-stop cause is present: do not start walking
    bool batt_low{false};          // warning only
    bool tof_uncal{false};         // the ToF has no floor baseline: a protective-stop cause (in block_walk too)
};

inline Reaction react(const LinkView& v, bool healthy, bool walking, bool autonomous) {
    Reaction r;
    if (v.hello_seen && !v.compatible) {
        r.estop = true;
        r.estop_reason = "safety link incompatible";
    } else if (!healthy) {
        r.estop = true;
        r.estop_reason = "safety link lost (no ESP_STATUS in time)";
    } else if (v.status.stop_flags & STOP_POWER_OFF) {
        r.estop = true;
        r.estop_reason = "motor power off (ESP32 coil off)";
    } else if (v.status.coil == 0) {
        r.estop = true;
        r.estop_reason = "motor power off (coil 0)";
    }
    if (healthy) {
        const uint8_t f = v.status.stop_flags;
        // without a floor baseline the obstacle distance means nothing, so it stops walking in both modes
        r.block_walk = (f & STOP_TOF_NEAR) || (f & STOP_TOF_UNCAL) || (autonomous && (f & STOP_TOF_FAULT));
        r.protective_stop = walking && r.block_walk;
        r.batt_low = (f & STOP_BATT_LOW) != 0;
        r.tof_uncal = (f & STOP_TOF_UNCAL) != 0;
    }
    return r;
}

} // namespace safety

#endif // SAFETY_SAFETY_LOGIC_HPP_
