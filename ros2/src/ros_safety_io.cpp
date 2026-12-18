#include "humanoid_controller/ros_safety_io.hpp"

#include <algorithm>
#include <cstring>

#include "humanoid_controller/topics.hpp"

namespace humanoid_controller {

RosSafetyIO::RosSafetyIO(rclcpp::Node& node, const safety::safety_link_config_t& config)
    : node_(node), config_(config) {
    pub_ = node.create_publisher<msg::SafetyHostState>(topics::kSafetyHostState, topics::data_qos());
    sub_ = node.create_subscription<humanoid_interfaces::msg::SafetyStatus>(
        topics::kSafetyStatus, topics::data_qos(), [this](humanoid_interfaces::msg::SafetyStatus::ConstSharedPtr m) {
            std::lock_guard<std::mutex> lock(mutex_);
            status_ = *m;
            status_time_ = std::chrono::steady_clock::now();
        });
    host_.mode = MODE_JOYSTICK;
}

void RosSafetyIO::start() {
    std::lock_guard<std::mutex> lock(mutex_);
    started_ = true;
}

void RosSafetyIO::stop() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!started_) return;
    host_.power_req = false;
    host_.soft_estop = false;
    host_.stood = false;
    for (int i = 0; i < 3; ++i) publish();   // tick not advanced: the counter stops as well
    started_ = false;
}

void RosSafetyIO::feed() {
    std::lock_guard<std::mutex> lock(mutex_);
    ++host_.tick;
}

void RosSafetyIO::set_host_state(uint8_t mode, bool power_req, bool soft_estop, bool stood) {
    std::lock_guard<std::mutex> lock(mutex_);
    host_.mode = mode;
    host_.power_req = power_req;
    host_.soft_estop = soft_estop;
    host_.stood = stood;
    if (started_) publish();
}

void RosSafetyIO::request_tof_cal() {
    std::lock_guard<std::mutex> lock(mutex_);
    ++host_.tof_cal_request_seq;
}

bool RosSafetyIO::request_rearm(bool host_estop_latched, const char** why) {
    const safety::LinkView v = view();
    const char* r = safety::rearm_refusal(v, healthy(v), host_estop_latched);
    if (why) *why = r;
    if (r) return false;
    std::lock_guard<std::mutex> lock(mutex_);
    host_.estop_latched = host_estop_latched;
    ++host_.rearm_request_seq;
    return true;
}

safety::LinkView RosSafetyIO::view() const {
    std::lock_guard<std::mutex> lock(mutex_);
    safety::LinkView v;
    if (!status_) return v;
    const auto& s = *status_;
    v.port_open = s.port_open;
    v.hello_seen = s.hello_seen;
    v.compatible = s.compatible;
    v.hello.proto_major = s.proto_major;
    v.hello.proto_minor = s.proto_minor;
    v.hello.fw_major = s.fw_major;
    v.hello.fw_minor = s.fw_minor;
    v.hello.fw_patch = s.fw_patch;
    std::memset(v.hello.git_hash, 0, sizeof(v.hello.git_hash));
    std::memcpy(v.hello.git_hash, s.git_hash.data(), std::min(s.git_hash.size(), sizeof(v.hello.git_hash)));
    v.hello.reset_reason = s.reset_reason;
    v.have_status = s.have_status;
    // age at the safety_link node plus the time since this message arrived: no message = an ageing status
    const auto since = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() -
                                                                             status_time_).count();
    v.status_age_ms = s.have_status ? s.status_age_ms + since : v.status_age_ms;
    v.status.state = s.state;
    v.status.trip_reason = s.trip_reason;
    v.status.faults = s.faults;
    v.status.stop_flags = s.stop_flags;
    v.status.coil = s.coil;
    v.status.motor_mv = s.motor_mv;
    v.status.tof_min_mm = s.tof_min_mm;
    v.status.tof_age_ms = s.tof_age_ms;
    v.status.uptime_ms = s.uptime_ms;
    v.crc_errors = s.crc_errors;
    return v;
}

void RosSafetyIO::publish() {
    host_.stamp = node_.now();
    try {
        pub_->publish(host_);
    } catch (const std::exception& e) {
        RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 1000, "safety host state not sent: %s", e.what());
    }
}

} // namespace humanoid_controller
