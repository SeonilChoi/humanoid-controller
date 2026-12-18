#include "safety/safety_link.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <string>

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <yaml-cpp/yaml.h>

namespace {

speed_t to_speed(uint32_t baud) {
    switch (baud) {
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default: throw std::runtime_error("[SafetyLink] unsupported baud rate " + std::to_string(baud));
    }
}

template <typename T>
void read_key(const YAML::Node& root, const char* key, T& value) {
    if (root[key]) value = root[key].as<T>();
}

} // namespace

safety::safety_link_config_t safety::load_safety_link_config(const std::string& file) {
    const YAML::Node root = YAML::LoadFile(file);
    if (!root || !root.IsMap()) throw std::runtime_error("[SafetyLink] invalid config file: " + file);
    safety_link_config_t c;
    read_key(root, "device", c.device);
    read_key(root, "baud", c.baud);
    read_key(root, "cmd_rate_hz", c.cmd_rate_hz);
    read_key(root, "hello_period_ms", c.hello_period_ms);
    read_key(root, "status_timeout_ms", c.status_timeout_ms);
    read_key(root, "loop_timeout_ms", c.loop_timeout_ms);
    read_key(root, "rearm_hold_ms", c.rearm_hold_ms);
    read_key(root, "tof_cal_hold_ms", c.tof_cal_hold_ms);
    read_key(root, "tof_cal_pulse_ms", c.tof_cal_pulse_ms);
    read_key(root, "stood_joint_tolerance", c.stood_joint_tolerance);
    read_key(root, "motor_power_timeout", c.motor_power_timeout);
    if (c.device.empty()) throw std::runtime_error("[SafetyLink] " + file + ": 'device' is empty.");
    if (c.cmd_rate_hz < 20.0 || c.cmd_rate_hz > 200.0) {
        throw std::runtime_error("[SafetyLink] " + file + ": cmd_rate_hz must be in [20, 200].");
    }
    if (c.hello_period_ms <= 0 || c.status_timeout_ms <= 0 || c.loop_timeout_ms <= 0) {
        throw std::runtime_error("[SafetyLink] " + file + ": periods and timeouts must be > 0.");
    }
    (void)to_speed(c.baud);   // reject an unsupported rate at load time
    return c;
}

safety::SafetyLink::SafetyLink(const safety_link_config_t& config)
    : config_(config), heartbeat_(config.loop_timeout_ms), tof_cal_(config.tof_cal_pulse_ms) {
    frame_parser_init(&parser_);
}

safety::SafetyLink::~SafetyLink() {
    stop();
}

int64_t safety::SafetyLink::now_ms() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

void safety::SafetyLink::start() {
    if (running_.load()) return;
    closing_.store(false);
    running_.store(true);
    thread_ = std::thread(&SafetyLink::run, this);
}

void safety::SafetyLink::stop() {
    if (!running_.load() && !thread_.joinable()) return;
    // a few frames with the power request cleared, so the ESP32 trips at once instead of on the heartbeat timeout
    closing_.store(true);
    const auto wait_ms = static_cast<int>(std::ceil(3.0 * 1000.0 / config_.cmd_rate_hz));   // three frames
    std::this_thread::sleep_for(std::chrono::milliseconds(wait_ms));
    running_.store(false);
    if (thread_.joinable()) thread_.join();
}

void safety::SafetyLink::set_host_state(uint8_t mode, bool power_req, bool soft_estop, bool stood) {
    std::lock_guard<std::mutex> lock(mutex_);
    mode_ = mode;
    power_req_ = power_req;
    soft_estop_ = soft_estop;
    stood_ = stood;
}

void safety::SafetyLink::request_tof_cal() {
    std::lock_guard<std::mutex> lock(mutex_);
    tof_cal_.trigger(now_ms());
}

bool safety::SafetyLink::request_rearm(bool host_estop_latched, const char** why) {
    const LinkView v = view();
    std::lock_guard<std::mutex> lock(mutex_);
    return rearm_.request(v, healthy(v), host_estop_latched, why);
}

safety::LinkView safety::SafetyLink::view() const {
    const int64_t now = now_ms();
    std::lock_guard<std::mutex> lock(mutex_);
    LinkView v;
    v.port_open = port_open_;
    v.hello_seen = hello_seen_;
    v.compatible = compatible_;
    v.hello = hello_;
    v.have_status = have_status_;
    if (have_status_) v.status_age_ms = now - status_ms_;
    v.status = status_;
    v.crc_errors = crc_errors_;
    return v;
}

bool safety::SafetyLink::open_port() {
    const int fd = ::open(config_.device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) return false;
    termios tio{};
    if (::tcgetattr(fd, &tio) != 0) {
        ::close(fd);
        return false;
    }
    // raw 8N1, no flow control, non-blocking reads (the thread polls). DTR / RTS are left as the driver sets them.
    ::cfmakeraw(&tio);
    tio.c_cflag &= ~static_cast<tcflag_t>(PARENB | CSTOPB | CSIZE | CRTSCTS);
    tio.c_cflag |= CS8 | CLOCAL | CREAD;
    tio.c_iflag &= ~static_cast<tcflag_t>(IXON | IXOFF | IXANY);
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    const speed_t speed = to_speed(config_.baud);
    if (::cfsetispeed(&tio, speed) != 0 || ::cfsetospeed(&tio, speed) != 0 || ::tcsetattr(fd, TCSANOW, &tio) != 0) {
        ::close(fd);
        return false;
    }
    ::tcflush(fd, TCIOFLUSH);
    fd_ = fd;
    frame_parser_init(&parser_);
    {
        std::lock_guard<std::mutex> lock(mutex_);
        port_open_ = true;
        hello_seen_ = false;   // the ESP32 may have reset: identify it again
        compatible_ = false;
    }
    std::cout << "[SafetyLink] opened " << config_.device << " at " << config_.baud << " baud" << std::endl;
    return true;
}

void safety::SafetyLink::close_port(const char* reason) {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
        if (reason) std::cerr << "[SafetyLink] " << config_.device << ": " << reason << ", reopening" << std::endl;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    port_open_ = false;
    hello_seen_ = false;
    compatible_ = false;
}

bool safety::SafetyLink::send_frame(uint8_t type, const uint8_t* payload, uint8_t len) {
    if (fd_ < 0) return false;
    uint8_t buf[FRAME_MAX_PAYLOAD + FRAME_OVERHEAD];
    const size_t n = frame_encode(type, payload, len, buf, sizeof(buf));
    if (n == 0) return false;
    const ssize_t w = ::write(fd_, buf, n);
    if (w < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) return false;   // next frame follows soon
        close_port(std::strerror(errno));
        return false;
    }
    return static_cast<size_t>(w) == n;
}

void safety::SafetyLink::send_hello() {
    const uint8_t payload[HOST_HELLO_LEN] = {PROTO_MAJOR, PROTO_MINOR};
    send_frame(MSG_HOST_HELLO, payload, HOST_HELLO_LEN);
}

void safety::SafetyLink::send_cmd(int64_t now) {
    host_cmd_t c{};
    c.counter = heartbeat_.next(now);
    {
        std::lock_guard<std::mutex> lock(mutex_);
        c.mode = mode_;
        c.flags = host_flags(compatible_, power_req_ && !closing_.load(), soft_estop_, stood_, tof_cal_.active(now));
        c.rearm_seq = rearm_.seq();
    }
    uint8_t payload[HOST_CMD_LEN];
    send_frame(MSG_HOST_CMD, payload, host_cmd_pack(&c, payload));
}

void safety::SafetyLink::handle_frame(const frame_parser_t& p, int64_t now) {
    if (p.type == MSG_ESP_STATUS) {
        esp_status_t s{};
        if (!esp_status_unpack(p.payload, p.len, &s)) return;
        std::lock_guard<std::mutex> lock(mutex_);
        status_ = s;
        status_ms_ = now;
        have_status_ = true;
        crc_errors_ = p.crc_errors;
    } else if (p.type == MSG_ESP_HELLO) {
        esp_hello_t h{};
        if (!esp_hello_unpack(p.payload, p.len, &h)) return;
        const bool compatible = h.proto_major == PROTO_MAJOR;
        bool first = false;
        bool warn = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            first = !hello_seen_;
            hello_seen_ = true;
            compatible_ = compatible;
            hello_ = h;
            warn = !compatible && !warned_incompatible_;
            if (warn) warned_incompatible_ = true;
        }
        if (first) {
            const std::string hash(h.git_hash, h.git_hash + sizeof(h.git_hash));
            std::cout << "[SafetyLink] ESP32 hello: protocol " << static_cast<int>(h.proto_major) << "."
                      << static_cast<int>(h.proto_minor) << ", firmware " << static_cast<int>(h.fw_major) << "."
                      << static_cast<int>(h.fw_minor) << "." << static_cast<int>(h.fw_patch) << " (" << hash
                      << "), reset reason " << static_cast<int>(h.reset_reason) << " ("
                      << reset_reason_name(h.reset_reason) << ")" << std::endl;
        }
        if (warn) {
            std::cerr << "[SafetyLink] safety link incompatible: ESP32 protocol major " << static_cast<int>(h.proto_major)
                      << ", controller " << PROTO_MAJOR << ". Motor power is never requested." << std::endl;
        }
    }
}

void safety::SafetyLink::run() {
    using clock = std::chrono::steady_clock;
    const auto period = std::chrono::duration_cast<clock::duration>(std::chrono::duration<double>(1.0 / config_.cmd_rate_hz));
    const auto hello_period = std::chrono::milliseconds(config_.hello_period_ms);
    constexpr auto kReopenPeriod = std::chrono::seconds(1);

    auto next_cmd = clock::now();
    auto next_hello = next_cmd;
    auto next_open = next_cmd;
    bool warned_open = false;

    while (running_.load()) {
        if (fd_ < 0) {
            const auto now = clock::now();
            if (now >= next_open) {
                if (open_port()) {
                    warned_open = false;
                    next_hello = clock::now();   // identify at once
                    next_cmd = next_hello;
                } else {
                    if (!warned_open) {
                        std::cerr << "[SafetyLink] cannot open " << config_.device << " (" << std::strerror(errno)
                                  << "), retrying every second" << std::endl;
                        warned_open = true;
                    }
                    next_open = now + kReopenPeriod;
                }
            }
            if (fd_ < 0) {
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
                continue;
            }
        }

        auto now = clock::now();
        if (now >= next_hello) {
            send_hello();
            next_hello = now + hello_period;
        }
        if (fd_ >= 0 && now >= next_cmd) {
            send_cmd(now_ms());
            next_cmd += period;
            if (next_cmd <= now) next_cmd = now + period;   // overrun: keep the period, do not burst
        }
        if (fd_ < 0) {
            next_open = clock::now() + kReopenPeriod;
            continue;
        }

        const auto wake = std::min(next_cmd, next_hello);
        now = clock::now();
        int timeout_ms = 0;
        if (wake > now) {
            const auto wait = std::chrono::duration_cast<std::chrono::microseconds>(wake - now).count();
            timeout_ms = static_cast<int>(std::min<long long>((wait + 999) / 1000, 100));
        }
        pollfd pfd{};
        pfd.fd = fd_;
        pfd.events = POLLIN;
        const int r = ::poll(&pfd, 1, timeout_ms);
        if (r < 0) {
            if (errno != EINTR) {
                close_port(std::strerror(errno));
                next_open = clock::now() + kReopenPeriod;
            }
            continue;
        }
        if (r == 0) continue;
        if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
            close_port("device lost");
            next_open = clock::now() + kReopenPeriod;
            continue;
        }
        if (pfd.revents & POLLIN) {
            uint8_t buf[256];
            const ssize_t n = ::read(fd_, buf, sizeof(buf));
            if (n < 0) {
                if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
                    close_port(std::strerror(errno));
                    next_open = clock::now() + kReopenPeriod;
                }
                continue;
            }
            if (n == 0) {   // readable but no data: the device went away
                close_port("end of file");
                next_open = clock::now() + kReopenPeriod;
                continue;
            }
            const int64_t t = now_ms();
            for (ssize_t i = 0; i < n; ++i) {
                if (frame_parser_feed(&parser_, buf[i])) handle_frame(parser_, t);
            }
        }
    }

    // stop(): the last frames carried no power request; close the port
    close_port(nullptr);
}
