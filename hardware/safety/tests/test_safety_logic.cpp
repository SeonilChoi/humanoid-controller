// Host rules of the ESP32 safety link (hardware/safety/include/safety/safety_logic.hpp): heartbeat counter, operator
// combos, re-arm sequence, HOST_CMD flags and the reactions to ESP_STATUS. No hardware; time is simulated.

#include <cstdint>

#include "safety/safety_logic.hpp"

#include "check.hpp"

using namespace safety;

namespace {

LinkView healthy_view(uint8_t state, uint8_t stop_flags, uint8_t coil) {
    LinkView v;
    v.port_open = true;
    v.hello_seen = true;
    v.compatible = true;
    v.have_status = true;
    v.status_age_ms = 10;
    v.status.state = state;
    v.status.stop_flags = stop_flags;
    v.status.coil = coil;
    return v;
}

void test_heartbeat_needs_main_loop() {
    HeartbeatCounter hb(60);
    // serial thread running, main loop never fed: the counter never moves
    for (int64_t t = 0; t < 200; t += 20) CHECK_EQ(hb.next(t), 0u);

    // main loop and serial thread both at 50 Hz, out of phase: every frame advances the counter
    uint32_t last = hb.value();
    for (int64_t t = 1000; t < 2000; t += 20) {
        hb.feed(t + 7);           // main loop tick
        const uint32_t c = hb.next(t + 13);   // HOST_CMD frame
        CHECK_EQ(c, last + 1);
        last = c;
    }

    // main loop hangs at 1987 ms; the serial thread keeps sending: the counter stops within loop_timeout_ms
    const int64_t hang = 1987;
    for (int64_t t = 2000; t < 3000; t += 20) {
        const uint32_t c = hb.next(t);
        if (t - hang <= 60) {
            CHECK_EQ(c, last + 1);
            last = c;
        } else {
            CHECK_EQ(c, last);    // frozen: the ESP32 trips on the stuck counter
        }
    }

    // the main loop comes back: the counter moves again
    hb.feed(3000);
    CHECK_EQ(hb.next(3005), last + 1);
}

void test_heartbeat_slow_main_loop() {
    // main loop slower than the frames but inside the timeout (e.g. 40 ms ticks): still advances every frame
    HeartbeatCounter hb(60);
    uint32_t last = 0;
    int64_t fed = -1000;
    for (int64_t t = 0; t < 1000; t += 20) {
        if (t % 40 == 0) {
            hb.feed(t);
            fed = t;
        }
        const uint32_t c = hb.next(t + 1);
        CHECK(t + 1 - fed <= 60);
        CHECK_EQ(c, last + 1);
        last = c;
    }
    CHECK(hb.loop_alive(1000));
    CHECK(!hb.loop_alive(1000 + 1000));
}

void test_combo_hold() {
    ComboHold combo(1000);
    // short press: nothing
    CHECK(!combo.update(true, 0));
    CHECK(!combo.update(true, 500));
    CHECK(!combo.update(false, 600));
    // a release in the middle restarts the hold time
    CHECK(!combo.update(true, 1000));
    CHECK(!combo.update(true, 1900));
    CHECK(!combo.update(false, 1920));
    CHECK(!combo.update(true, 1940));
    CHECK(!combo.update(true, 2900));
    // held for the full time: fires exactly once
    CHECK(combo.update(true, 2940));
    CHECK(!combo.update(true, 2960));
    CHECK(!combo.update(true, 9000));
    // released and held again: fires again
    CHECK(!combo.update(false, 9020));
    CHECK(!combo.update(true, 9040));
    CHECK(combo.update(true, 10040));
}

void test_flag_pulse() {
    FlagPulse pulse(200);
    CHECK(!pulse.active(0));
    pulse.trigger(1000);
    CHECK(pulse.active(1000));
    CHECK(pulse.active(1199));
    CHECK(!pulse.active(1200));
    CHECK(!pulse.active(999));
}

void test_rearm_rules() {
    RearmSequencer seq;
    const char* why = nullptr;

    // healthy and tripped: accepted, one increment per request
    LinkView v = healthy_view(ST_TRIPPED, STOP_POWER_OFF, 0);
    CHECK(seq.request(v, true, false, &why));
    CHECK(why == nullptr);
    CHECK_EQ(seq.seq(), 1);
    CHECK(seq.request(v, true, false, &why));
    CHECK_EQ(seq.seq(), 2);

    // link not healthy
    CHECK(!seq.request(v, false, false, &why));
    CHECK(why != nullptr);
    CHECK_EQ(seq.seq(), 2);

    // latched ESP32 fault
    LinkView f = v;
    f.status.faults = FAULT_WELD;
    CHECK(!seq.request(f, true, false, &why));
    f.status.faults = 0;
    f.status.state = ST_FAULT;
    CHECK(!seq.request(f, true, false, &why));
    CHECK_EQ(seq.seq(), 2);

    // already armed: nothing to re-arm
    CHECK(!seq.request(healthy_view(ST_ARMED, 0, 1), true, false, &why));
    CHECK(!seq.request(healthy_view(ST_ARMING, 0, 1), true, false, &why));

    // the controller latched an emergency stop in this run
    CHECK(!seq.request(v, true, true, &why));

    // incompatible firmware
    LinkView inc = v;
    inc.compatible = false;
    CHECK(!seq.request(inc, link_healthy(inc, 200), false, &why));
    CHECK_EQ(seq.seq(), 2);

    // u8 wraps
    RearmSequencer wrap;
    for (int i = 0; i < 256; ++i) wrap.request(v, true, false);
    CHECK_EQ(wrap.seq(), 0);
}

void test_rearm_combo_to_seq() {
    // the full chain: a combo held 1 s while the link is healthy gives exactly one rearm_seq step per press
    ComboHold combo(1000);
    RearmSequencer seq;
    const LinkView v = healthy_view(ST_TRIPPED, STOP_POWER_OFF, 0);
    for (int64_t t = 0; t <= 3000; t += 20) {
        const bool pressed = t >= 100 && t < 2500;   // one long press
        if (combo.update(pressed, t)) seq.request(v, true, false);
    }
    CHECK_EQ(seq.seq(), 1);
}

void test_host_flags() {
    CHECK_EQ(host_flags(true, true, false, false, false), CMD_POWER_REQ);
    CHECK_EQ(host_flags(false, true, false, false, false), 0);                 // never over an incompatible link
    CHECK_EQ(host_flags(true, false, false, false, false), 0);
    CHECK_EQ(host_flags(true, true, true, false, false), CMD_POWER_REQ | CMD_SOFT_ESTOP);
    CHECK_EQ(host_flags(true, true, true, true, false), CMD_POWER_REQ | CMD_SOFT_ESTOP | CMD_STOOD);
    CHECK_EQ(host_flags(true, true, false, true, false), CMD_POWER_REQ);      // STOOD only during a soft e-stop
    CHECK_EQ(host_flags(true, false, false, false, true), CMD_TOF_CAL);
}

void test_link_health() {
    LinkView v = healthy_view(ST_ARMED, 0, 1);
    v.status_age_ms = 200;
    CHECK(link_healthy(v, 200));
    v.status_age_ms = 201;
    CHECK(!link_healthy(v, 200));
    v.status_age_ms = 0;
    v.compatible = false;
    CHECK(!link_healthy(v, 200));
    LinkView none;
    CHECK(!link_healthy(none, 200));
}

void test_reactions() {
    // armed, nothing reported
    Reaction r = react(healthy_view(ST_ARMED, 0, 1), true, true, false);
    CHECK(!r.estop && !r.protective_stop && !r.block_walk && !r.batt_low);

    // link lost: emergency stop
    LinkView lost = healthy_view(ST_ARMED, 0, 1);
    lost.status_age_ms = 500;
    r = react(lost, link_healthy(lost, 200), true, false);
    CHECK(r.estop);
    CHECK(r.estop_reason != nullptr);

    // power off flag or coil 0: emergency stop
    CHECK(react(healthy_view(ST_TRIPPED, STOP_POWER_OFF, 0), true, false, false).estop);
    CHECK(react(healthy_view(ST_ARMED, 0, 0), true, false, false).estop);

    // incompatible: emergency stop
    LinkView inc = healthy_view(ST_TRIPPED, 0, 0);
    inc.compatible = false;
    CHECK(react(inc, false, false, false).estop);

    // ToF near: protective stop while walking, ignored while standing (but walking may not start)
    r = react(healthy_view(ST_ARMED, STOP_TOF_NEAR, 1), true, true, false);
    CHECK(r.protective_stop && r.block_walk && !r.estop);
    r = react(healthy_view(ST_ARMED, STOP_TOF_NEAR, 1), true, false, false);
    CHECK(!r.protective_stop && r.block_walk && !r.estop);

    // ToF fault: only in autonomous mode
    r = react(healthy_view(ST_ARMED, STOP_TOF_FAULT, 1), true, true, false);
    CHECK(!r.protective_stop && !r.block_walk);
    r = react(healthy_view(ST_ARMED, STOP_TOF_FAULT, 1), true, true, true);
    CHECK(r.protective_stop && r.block_walk);

    // battery low: warning only
    r = react(healthy_view(ST_ARMED, STOP_BATT_LOW, 1), true, true, false);
    CHECK(r.batt_low && !r.estop && !r.protective_stop);

    // ToF uncalibrated: warning
    CHECK(react(healthy_view(ST_ARMED, STOP_TOF_UNCAL, 1), true, false, false).tof_uncal);
}

} // namespace

int main() {
    test_heartbeat_needs_main_loop();
    test_heartbeat_slow_main_loop();
    test_combo_hold();
    test_flag_pulse();
    test_rearm_rules();
    test_rearm_combo_to_seq();
    test_host_flags();
    test_link_health();
    test_reactions();
    return test::result("test_safety_logic");
}
