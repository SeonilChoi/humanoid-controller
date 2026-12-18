#ifndef MOTOR_MASTER_UNITREE_MASTER_HPP_
#define MOTOR_MASTER_UNITREE_MASTER_HPP_

#include <atomic>
#include <cerrno>
#include <string>
#include <chrono>
#include <memory>
#include <cstring>
#include <cstdint>
#include <cstddef>
#include <iostream>
#include <stdexcept>

#include <poll.h>
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>

#include "hardware/motor/motor_master.hpp"
#include "hardware/motor/unitree_driver.hpp"

namespace unitree {

constexpr speed_t UNITREE_BAUDRATE = B4000000;
constexpr auto TIMEOUT = std::chrono::microseconds(10000);
// Reply wait per motor. 8 motors share the bus in one 8 ms cycle (a 16-byte reply takes ~40 us at 4 Mbaud), so a
// missed reply must not eat the whole cycle: with 10 ms every miss delayed all 8 motors by more than a cycle
// (10-24 walk: hip / knee feedback stale on 10-17 % of the control steps, up to 150 ms).
constexpr auto RX_TIMEOUT = std::chrono::microseconds(2000);
constexpr int MAX_CONSECUTIVE_FAILURES = 5;

class UnitreeMaster : public motor_interface::MotorMaster {
public:
    UnitreeMaster(uint32_t period, const std::string& device)
    : motor_interface::MotorMaster(period), device_(device) {}

    virtual ~UnitreeMaster() {
        if (fd_ >= 0) {
            ::close(fd_);
            fd_ = -1;
        }
    }

    void add_motor(uint8_t id, double gear_ratio, int8_t axis, uint32_t pulse_per_revolution, double min, double max) override {
        drivers_[id] = std::make_unique<unitree::UnitreeDriver>(id, gear_ratio, axis, pulse_per_revolution, min, max);
        ids_[n_ids_++] = id;
    }

    void initialize() override {
        fd_ = ::open(device_.c_str(), O_RDWR | O_NOCTTY);
        if (fd_ < 0) throw std::runtime_error("[UnitreeMaster::initialize] Failed to open serial port.");

        termios tio{};
        if (::tcgetattr(fd_, &tio) != 0) throw std::runtime_error("[UnitreeMaster::initialize] tcgetattr failed.");

        ::cfmakeraw(&tio);

        tio.c_cflag |= CLOCAL | CREAD;
        tio.c_cflag &= ~PARENB;
        tio.c_cflag &= ~CSTOPB;
        tio.c_cflag &= ~CSIZE;
        tio.c_cflag |= CS8;

        if (::cfsetispeed(&tio, UNITREE_BAUDRATE) != 0 ||
            ::cfsetospeed(&tio, UNITREE_BAUDRATE) != 0) {
            throw std::runtime_error("[UnitreeMaster::initialize] Failed to set baudrate.");
        }

        tio.c_cc[VMIN] = 0;
        tio.c_cc[VTIME] = 0;

        if (::tcflush(fd_, TCIOFLUSH) != 0) throw std::runtime_error("[UnitreeMaster::initialize] Failed to flush serial port.");

        if (::tcsetattr(fd_, TCSANOW, &tio) != 0) throw std::runtime_error("[UnitreeMaster::initialize] Failed to configure serial port.");
    }

    void shutdown() override {
        if (fd_ >= 0) ::tcflush(fd_, TCIOFLUSH);

        for (auto& [id, driver] : drivers_) {
            try {
                uint8_t tx[TX_PACKET_SIZE]{};
                const std::size_t tx_size = driver->disable(tx, sizeof(tx));

                send_packet(tx, tx_size);

                uint8_t rx[RX_PACKET_SIZE]{};
                const std::size_t rx_size = receive_packet(rx, sizeof(rx));

                motor_interface::motor_state_t status{};
                driver->decode(rx, rx_size, status);
            } catch (const std::exception& e) {
                std::cerr << "[UnitreeMaster::shutdown] id " << static_cast<int>(id)
                          << ": " << e.what() << std::endl;
            }
        }
    }

    void update(const motor_interface::motor_command_t* commands, motor_interface::motor_state_t* status) override {
        for (uint8_t i = 0; i < n_ids_; ++i) {
            const uint8_t id = ids_[i];
            auto& driver = *drivers_.at(id);

            uint8_t tx[TX_PACKET_SIZE]{};
            const std::size_t tx_size = driver.encode(commands[i], tx, sizeof(tx));

            // drop a late reply of the previous motor: read now it would fail this motor's ID check as well
            ::tcflush(fd_, TCIFLUSH);
            send_packet(tx, tx_size);

            // a missed reply keeps the previous status, only repeated misses are fatal
            try {
                uint8_t rx[RX_PACKET_SIZE]{};
                const std::size_t rx_size = receive_packet(rx, sizeof(rx));

                driver.decode(rx, rx_size, status[i]);
                if (failures_[i] >= MAX_CONSECUTIVE_FAILURES) {
                    std::cerr << "[UnitreeMaster::update] id " << static_cast<int>(id) << ": link back." << std::endl;
                }
                failures_[i] = 0;
            } catch (const std::exception& e) {
                // repeated misses no longer stop the thread: keep sending the last command and keep retrying; the robot
                // sees comm_lost() and holds its pose (the robot controller)
                ++failures_[i];
                if (failures_[i] < MAX_CONSECUTIVE_FAILURES) {
                    std::cerr << "[UnitreeMaster::update] id " << static_cast<int>(id) << ": " << e.what() << std::endl;
                } else if (failures_[i] == MAX_CONSECUTIVE_FAILURES) {
                    std::cerr << "[UnitreeMaster::update] id " << static_cast<int>(id) << ": " << e.what()
                              << " - link LOST (" << MAX_CONSECUTIVE_FAILURES << " misses in a row), retrying." << std::endl;
                }
                ::tcflush(fd_, TCIFLUSH);
            }
        }
        bool lost = false;
        for (uint8_t i = 0; i < n_ids_; ++i) lost = lost || failures_[i] >= MAX_CONSECUTIVE_FAILURES;
        lost_.store(lost);
    }

    bool comm_lost() const override { return lost_.load(); }

private:
    void send_packet(const uint8_t* tx, std::size_t size) {
        std::size_t total = 0;

        const auto deadline = std::chrono::steady_clock::now() + TIMEOUT;

        while (total < size) {
            if (std::chrono::steady_clock::now() >= deadline) throw std::runtime_error("[Unitree::send_packet] timeout.");

            const ssize_t written = ::write(fd_, tx + total, size - total);

            if (written > 0) {
                total += static_cast<std::size_t>(written);
                continue;
            }

            if (written < 0) {
                if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) continue;
            }
            throw std::runtime_error("[UnitreeMaster::send_packet] Failed to write serial data");
        }

        ::tcdrain(fd_);
    }

    void wait_readable(std::chrono::steady_clock::time_point deadline) {
        while (true) {
            const auto now = std::chrono::steady_clock::now();
            if (now >= deadline) throw std::runtime_error("[UnitreeMaster::receive_packet] timeout.");

            const auto remaining = std::chrono::duration_cast<std::chrono::nanoseconds>(deadline - now);

            timespec ts{};
            ts.tv_sec = static_cast<time_t>(remaining.count() / 1'000'000'000LL);
            ts.tv_nsec = static_cast<long>(remaining.count() % 1'000'000'000LL);

            pollfd pfd{};
            pfd.fd = fd_;
            pfd.events = POLLIN;

            const int ret = ::ppoll(&pfd, 1, &ts, nullptr);
            if (ret < 0) {
                if (errno == EINTR) continue;
                throw std::runtime_error("[UnitreeMaster::receive_packet] ppoll failed.");
            }

            if (ret == 0) throw std::runtime_error("[UnitreeMaster::receive_packet] timeout.");

            if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
                throw std::runtime_error("[UnitreeMaster::receive_packet] serial error.");
            }

            return;
        }
    }

    std::size_t read_bytes(uint8_t* buffer, std::size_t size, std::chrono::steady_clock::time_point deadline) {
        std::size_t total = 0;

        while (total < size) {
            wait_readable(deadline);

            const ssize_t received = ::read(fd_, buffer + total, size - total);

            if (received > 0) {
                total += static_cast<std::size_t>(received);
                continue;
            }

            if (received < 0) {
                if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) continue;
                throw std::runtime_error("[UnitreeMaster::receive_packet] read failed.");
            }
        }

        return total;
    }

    std::size_t receive_packet(uint8_t* rx, std::size_t size) {
        if (size < 2) throw std::runtime_error("[UnitreeMaster::receive_packet] Invalid buffer size.");

        const auto deadline = std::chrono::steady_clock::now() + RX_TIMEOUT;

        bool saw_header = false;
        while (!saw_header) {
            uint8_t byte{};
            read_bytes(&byte, 1, deadline);

            if (byte != 0xFD) continue;

            read_bytes(&byte, 1, deadline);
            if (byte == 0xEE) {
                saw_header = true;
            }
        }

        rx[0] = 0xFD;
        rx[1] = 0xEE;
        read_bytes(rx + 2, size - 2, deadline);

        return size;
    }

    std::string device_;

    int fd_{-1};

    int failures_[motor_interface::MAX_MOTORS]{};

    std::atomic<bool> lost_{false};
};

}

#endif // MOTOR_MASTER_UNITREE_MASTER_HPP_