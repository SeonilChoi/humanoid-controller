#ifndef SAFETY_SAFETY_LINK_HPP_
#define SAFETY_SAFETY_LINK_HPP_

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>

#include "safety_frame/frame.h"
#include "safety/safety_logic.hpp"
#include "safety/safety_proto.hpp"

namespace safety {

// config/robot/<robot>/safety_link.yaml
struct safety_link_config_t {
    std::string device{"/dev/esp32_safety"};   // ESP32-S3 USB serial (udev symlink, requirements/udev-rules.sh)
    uint32_t baud{460800};
    double cmd_rate_hz{50.0};                  // HOST_CMD rate
    int64_t hello_period_ms{1000};             // HOST_HELLO period
    int64_t status_timeout_ms{200};            // no ESP_STATUS for longer = link lost = emergency stop
    int64_t loop_timeout_ms{60};               // main loop must feed within this, or the counter stops
    int64_t rearm_hold_ms{1000};               // re-arm combo hold time
    int64_t tof_cal_hold_ms{1000};             // ToF floor calibration combo hold time
    int64_t tof_cal_pulse_ms{200};             // CMD_TOF_CAL stays set this long per request
    double stood_joint_tolerance{0.1};         // rad: software e-stop "stood" = every joint this close to the target
    double motor_power_timeout{10.0};          // s: after ARMED, motors must answer within this
};

safety_link_config_t load_safety_link_config(const std::string& file);

// Host side of the serial link to the ESP32-S3 safety board (protocol: safety_frame/frame.h).
// One thread owns the port: HOST_HELLO every hello_period_ms, HOST_CMD at cmd_rate_hz on a steady period, and it
// parses ESP_HELLO / ESP_STATUS. The port is reopened after a USB drop. Opening the port may reset the ESP32 through
// DTR / RTS; that is fine because it boots tripped.
// What a controller needs from the safety link. SafetyLink below is the serial link in this process; a ROS 2
// controller node uses one that talks to the safety_link node instead (ros2/, RosSafetyIO).
class SafetyIO {
public:
    virtual ~SafetyIO() = default;

    virtual void start() = 0;

    virtual void stop() = 0;

    virtual void feed() = 0;

    virtual void set_host_state(uint8_t mode, bool power_req, bool soft_estop, bool stood) = 0;

    virtual void request_tof_cal() = 0;

    virtual bool request_rearm(bool host_estop_latched, const char** why) = 0;

    virtual LinkView view() const = 0;

    virtual const safety_link_config_t& config() const = 0;

    bool healthy(const LinkView& v) const { return link_healthy(v, config().status_timeout_ms); }
};

class SafetyLink : public SafetyIO {
public:
    explicit SafetyLink(const safety_link_config_t& config);

    ~SafetyLink();

    SafetyLink(const SafetyLink&) = delete;

    SafetyLink& operator=(const SafetyLink&) = delete;

    void start() override;

    // Sends a few HOST_CMD frames without CMD_POWER_REQ (the ESP32 trips with "host cleared the power request"),
    // then closes the port.
    void stop() override;

    // main control loop tick (see HeartbeatCounter)
    void feed() override { heartbeat_.feed(now_ms()); }

    // HOST_CMD fields from the controller: mode (MODE_JOYSTICK / MODE_AUTONOMOUS), operator power request, software
    // e-stop and its "stood" flag.
    void set_host_state(uint8_t mode, bool power_req, bool soft_estop, bool stood) override;

    // Rising edge of CMD_TOF_CAL: the ESP32 takes the current ToF frame as the floor baseline.
    void request_tof_cal() override;

    // Advances rearm_seq if the rules allow it (rearm_refusal); *why gets the reason when refused.
    bool request_rearm(bool host_estop_latched, const char** why) override;

    LinkView view() const override;

    const safety_link_config_t& config() const override { return config_; }

    static int64_t now_ms();

private:
    void run();

    bool open_port();

    void close_port(const char* reason);

    bool send_frame(uint8_t type, const uint8_t* payload, uint8_t len);

    void send_hello();

    void send_cmd(int64_t now);

    void handle_frame(const frame_parser_t& p, int64_t now);

    const safety_link_config_t config_;

    std::atomic<bool> running_{false};

    std::atomic<bool> closing_{false};   // stop(): power request off in the last frames

    std::thread thread_;

    int fd_{-1};                         // serial thread only

    frame_parser_t parser_{};            // serial thread only

    HeartbeatCounter heartbeat_;

    mutable std::mutex mutex_;           // guards everything below

    uint8_t mode_{MODE_JOYSTICK};

    bool power_req_{false};

    bool soft_estop_{false};

    bool stood_{false};

    FlagPulse tof_cal_;

    RearmSequencer rearm_;

    bool port_open_{false};

    bool hello_seen_{false};

    bool compatible_{false};

    esp_hello_t hello_{};

    bool have_status_{false};

    esp_status_t status_{};

    int64_t status_ms_{0};

    uint32_t crc_errors_{0};

    bool warned_incompatible_{false};
};

} // namespace safety

#endif // SAFETY_SAFETY_LINK_HPP_
