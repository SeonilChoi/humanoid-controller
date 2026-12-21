#include <cerrno>
#include <iostream>
#include <stdexcept>

#include <fcntl.h>
#include <poll.h>
#include <unistd.h>
#include <termios.h>

#include "hardware/imu/iahrs_stream.hpp"

namespace {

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
            throw std::runtime_error("[IahrsStream] Invalid baudrate.");
    }
}

double steady_seconds() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

} // namespace

imu::IahrsStream::IahrsStream(uint32_t period, const std::string& device, uint32_t baudrate, uint32_t sync_data)
: sensor_interface::Imu(period, device, baudrate), sync_data_(sync_data) {
    const uint32_t needed = iahrs_sync::kAcceleration | iahrs_sync::kAngularVelocity;

    if (iahrs_sync::value_count(sync_data) < 0 || (sync_data & needed) != needed) {
        throw std::runtime_error("[IahrsStream] sync_data needs acceleration and angular velocity (0x004 | 0x008) and "
                                 "only known bits.");
    }

    to_speed(baudrate);
}

imu::IahrsStream::~IahrsStream() {
    shutdown();
}

void imu::IahrsStream::initialize() {
    if (initialized_) return;

    if (!open_port()) throw std::runtime_error("[IahrsStream::initialize] Failed to open " + device_ + ".");

    // Listen only: the IMU must already send its sync data on this port, at this baud rate, with this data mask.
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(kFirstSampleTimeoutMs);
    int samples = 0;

    while (samples == 0 && std::chrono::steady_clock::now() < deadline) {
        samples = poll_port(50);

        if (samples < 0) break;
    }

    if (samples <= 0) {
        close_port();

        throw std::runtime_error("[IahrsStream::initialize] No sync data on " + device_ +
                                 " (is the sync output on, with this baud rate and data mask? tools/iahrs_setup).");
    }

    initialized_ = true;
}

void imu::IahrsStream::update() {
    if (!initialized_) return;

    if (fd_ < 0) {
        const auto now = std::chrono::steady_clock::now();

        if (now - last_open_try_ < kReopenInterval) return;

        if (!open_port()) return;

        {
            std::lock_guard<std::mutex> lock(mutex_);
            ++counters_.reopened;
        }

        std::cerr << "[IahrsStream::update] " << device_ << " reopened." << std::endl;
    }

    if (poll_port(0) < 0) {
        std::cerr << "[IahrsStream::update] " << device_ << " port error; reopening." << std::endl;

        close_port();
    }
}

void imu::IahrsStream::read(sensor_interface::imu_data_t& data) {
    std::lock_guard<std::mutex> lock(mutex_);
    data = data_;
}

void imu::IahrsStream::drain(std::vector<Stamped>& out) {
    std::lock_guard<std::mutex> lock(mutex_);
    out.insert(out.end(), queue_.begin(), queue_.end());
    queue_.clear();
}

imu::IahrsStream::Counters imu::IahrsStream::counters() {
    std::lock_guard<std::mutex> lock(mutex_);
    return counters_;
}

void imu::IahrsStream::shutdown() {
    close_port();

    initialized_ = false;
}

bool imu::IahrsStream::open_port() {
    last_open_try_ = std::chrono::steady_clock::now();

    const int fd = ::open(device_.c_str(), O_RDONLY | O_NOCTTY | O_NONBLOCK);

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
    splitter_.reset();

    return true;
}

void imu::IahrsStream::close_port() {
    if (fd_ < 0) return;

    ::close(fd_);
    fd_ = -1;
}

int imu::IahrsStream::poll_port(int timeout_ms) {
    if (fd_ < 0) return -1;

    struct pollfd pfd{fd_, POLLIN, 0};
    const int ready = ::poll(&pfd, 1, timeout_ms);

    if (ready < 0) return errno == EINTR ? 0 : -1;

    if (ready == 0) return 0;

    if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) return -1;

    lines_.clear();

    char buffer[4096];

    while (true) {
        const ssize_t n = ::read(fd_, buffer, sizeof(buffer));

        if (n < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) break;
            if (errno == EINTR) continue;
            return -1;
        }

        if (n == 0) {
            if (lines_.empty()) return -1;   // readable but no data: the device is gone
            break;
        }

        splitter_.feed(buffer, static_cast<std::size_t>(n), lines_);

        if (static_cast<std::size_t>(n) < sizeof(buffer)) break;
    }

    const double now = steady_seconds();
    int samples = 0;

    std::lock_guard<std::mutex> lock(mutex_);

    for (const std::string& line : lines_) {
        Stamped stamped;

        if (!iahrs_sync::parse_line(line, sync_data_, stamped.sample)) {
            ++counters_.bad_lines;
            continue;
        }

        stamped.host_time = now;

        const iahrs_sync::Sample& s = stamped.sample;

        for (int i = 0; i < 3; ++i) {
            data_.angular_velocity[i] = s.angular_velocity[i];
            data_.linear_acceleration[i] = s.acceleration[i];
        }

        if (s.fields & iahrs_sync::kQuaternion) {
            for (int i = 0; i < 4; ++i) data_.orientation[i] = s.orientation[i];
        }

        if (s.fields & iahrs_sync::kTemperature) data_.temperature = s.temperature;

        if (queue_.size() >= kQueueLimit) {
            queue_.pop_front();
            ++counters_.dropped;
        }

        queue_.push_back(stamped);
        ++counters_.samples;
        ++samples;
    }

    return samples;
}
