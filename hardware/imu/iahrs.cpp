#include <cmath>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <stdexcept>

#include <fcntl.h>
#include <poll.h>
#include <unistd.h>
#include <termios.h>

#include "hardware/imu/iahrs.hpp"

namespace {

constexpr double kDegToRad = M_PI / 180.0;
constexpr double kStandardGravity = 9.80665;

speed_t to_speed(uint32_t baudrate) {
    switch (baudrate) {
	case 9600:
	    return B9600;
	case 19200:
	    return B19200;
	case 38400:
	    return B38400;
	case 57600:
	    return B57600;
	case 115200:
	    return B115200;
	case 230400:
	    return B230400;
	case 460800:
	    return B460800;
	case 921600:
	    return B921600;
	default:
	    throw std::runtime_error("[Iahrs] Invalid baudrate.");
    }
}

} // namespace

imu::Iahrs::~Iahrs() {
    shutdown();
}

void imu::Iahrs::initialize() {
    if (initialized_) return;

    if (!open_port()) throw std::runtime_error("[Iahrs::initialize] Failed to open " + device_ + ".");

    // The first request after opening is sometimes lost; accept the device once it answers a quaternion.
    double values[4];
    bool found = false;

    for (int i = 0; i < 5 && !found; ++i) {
        found = send_recv("q", values, 4) == 4;
    }

    if (!found) {
        close_port();

        throw std::runtime_error("[Iahrs::initialize] iAHRS device not found on " + device_ + ".");
    }

    initialized_ = true;

    update();
}

void imu::Iahrs::update() {
    if (!initialized_) return;

    if (fd_ < 0) {
        const auto now = std::chrono::steady_clock::now();

        if (now - last_open_try_ < kReopenInterval) return;

        if (!open_port()) return;

        std::cerr << "[Iahrs::update] " << device_ << " reopened." << std::endl;
    }

    sensor_interface::imu_data_t data;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        data = data_;
    }

    double values[4];
    int n;

    if ((n = send_recv("q", values, 4)) == 4) {
        const double norm = std::sqrt(values[0] * values[0] + values[1] * values[1] +
                                      values[2] * values[2] + values[3] * values[3]);

        if (norm > 0.5) {
            for (int i = 0; i < 4; ++i) data.orientation[i] = values[i] / norm;
        }
    }

    if (n >= 0 && (n = send_recv("g", values, 3)) == 3) {
        for (int i = 0; i < 3; ++i) data.angular_velocity[i] = values[i] * kDegToRad;
    }

    if (n >= 0 && (n = send_recv("a", values, 3)) == 3) {
        for (int i = 0; i < 3; ++i) data.linear_acceleration[i] = values[i] * kStandardGravity;
    }

    if (n >= 0 && update_count_++ % kTemperatureEvery == 0 && (n = send_recv("t", values, 1)) == 1) {
        data.temperature = values[0];
    }

    if (n < 0) {
        std::cerr << "[Iahrs::update] " << device_ << " port error; reopening." << std::endl;

        close_port();
    }

    {
        std::lock_guard<std::mutex> lock(mutex_);
        data_ = data;
    }
}

void imu::Iahrs::read(sensor_interface::imu_data_t& data) {
    std::lock_guard<std::mutex> lock(mutex_);
    data = data_;
}

void imu::Iahrs::shutdown() {
    close_port();

    initialized_ = false;
}

bool imu::Iahrs::open_port() {
    last_open_try_ = std::chrono::steady_clock::now();

    const int fd = ::open(device_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);

    if (fd < 0) return false;

    struct termios tio{};

    if (tcgetattr(fd, &tio) != 0) {
        ::close(fd);
        return false;
    }

    cfmakeraw(&tio);
    tio.c_cflag = CS8 | CLOCAL | CREAD;
    tio.c_iflag &= ~(IXON | IXOFF);
    cfsetspeed(&tio, to_speed(baudrate_));
    tio.c_cc[VTIME] = 0;
    tio.c_cc[VMIN] = 0;

    if (tcsetattr(fd, TCSAFLUSH, &tio) != 0) {
        ::close(fd);
        return false;
    }

    fd_ = fd;

    return true;
}

void imu::Iahrs::close_port() {
    if (fd_ < 0) return;

    ::close(fd_);
    fd_ = -1;
}

int imu::Iahrs::send_recv(const char* command, double* values, int max_values) {
    if (fd_ < 0) return -1;

    // Drop a late reply of an earlier request.
    tcflush(fd_, TCIFLUSH);

    const std::size_t command_len = std::strlen(command);

    char request[16];
    if (command_len + 2 > sizeof(request)) return 0;
    std::memcpy(request, command, command_len);
    request[command_len] = '\n';

    if (::write(fd_, request, command_len + 1) != static_cast<ssize_t>(command_len + 1)) return -1;

    constexpr std::size_t kBufferSize = 256;
    char buffer[kBufferSize + 1];
    std::size_t len = 0;

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(kTimeoutMs);

    while (len < kBufferSize) {
        const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
            deadline - std::chrono::steady_clock::now()).count();

        if (remaining <= 0) break;

        struct pollfd pfd{fd_, POLLIN, 0};
        const int ready = ::poll(&pfd, 1, static_cast<int>(remaining));

        if (ready < 0) {
            if (errno == EINTR) continue;
            return -1;
        }

        if (ready == 0) break;

        if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) return -1;

        const ssize_t n = ::read(fd_, buffer + len, kBufferSize - len);

        if (n < 0) {
            if (errno == EAGAIN || errno == EINTR) continue;
            return -1;
        }

        if (n == 0) return -1;   // readable but no data: the device is gone

        len += static_cast<std::size_t>(n);

        if (buffer[len - 1] == '\n') break;
    }

    buffer[len] = '\0';

    // Reply: "<command>=v0,v1,...\r\n"; errors start with '!'.
    if (len <= command_len || std::strncmp(buffer, command, command_len) != 0 || buffer[command_len] != '=') return 0;

    int count = 0;
    char* p = buffer + command_len + 1;

    while (count < max_values) {
        char* end = nullptr;
        const double v = std::strtod(p, &end);

        if (end == p) break;

        values[count++] = v;

        if (*end != ',') break;

        p = end + 1;
    }

    return count;
}
