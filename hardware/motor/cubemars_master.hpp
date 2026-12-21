#ifndef MOTOR_MASTER_CUBEMARS_MASTER_HPP_
#define MOTOR_MASTER_CUBEMARS_MASTER_HPP_

#include <atomic>
#include <cerrno>
#include <chrono>
#include <string>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <stdexcept>

#include <poll.h>
#include <unistd.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <linux/can.h>
#include <linux/can/raw.h>

#include "hardware/motor/motor_master.hpp"
#include "hardware/motor/cubemars_driver.hpp"

namespace cubemars {

// Reply wait per motor. A reply frame takes ~0.1 ms at 1 Mbit/s; without a limit one silent motor blocked the read
// forever, the thread stopped and nobody saw a lost link.
constexpr auto RX_TIMEOUT = std::chrono::microseconds(2000);
constexpr int MAX_CONSECUTIVE_FAILURES = 5;

class CubemarsMaster : public motor_interface::MotorMaster {
public:
    CubemarsMaster(uint32_t period, const std::string& device)
    : motor_interface::MotorMaster(period), device_(device) {}

    virtual ~CubemarsMaster() {
        if (socket_ >= 0) {
            ::close(socket_);
            socket_ = -1;
        }
    }

    void add_motor(uint8_t id, double gear_ratio, int8_t axis, uint32_t pulse_per_revolution, double min, double max) override {
        drivers_[id] = std::make_unique<cubemars::CubemarsDriver>(id, gear_ratio, axis, pulse_per_revolution, min, max);
        ids_[n_ids_++] = id;
    }

    void initialize() override {
        socket_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);

        if (socket_ < 0) throw std::runtime_error("[CubemarsMaster::initialize] Failed to create CAN socket.");

        ifreq ifr{};
        std::strncpy(ifr.ifr_name, device_.c_str(), IFNAMSIZ - 1);

        if (::ioctl(socket_, SIOCGIFINDEX, &ifr) < 0) {
            throw std::runtime_error("[CubemarsMaster::initialize] Failed to get interface index.");
        }

        sockaddr_can addr{};
        addr.can_family = AF_CAN;
        addr.can_ifindex = ifr.ifr_ifindex;

        if (::bind(socket_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
            throw std::runtime_error("[CubemarsMaster::initialize] Failed to bind CAN socket.");
        }

        for (auto& [id, driver] : drivers_) {
            uint8_t buffer[TX_PACKET_SIZE]{};

            const std::size_t size = driver->enable(buffer, sizeof(buffer));

            can_frame frame{};
            frame.can_id = id;
            frame.can_dlc = static_cast<__u8>(size);

            std::memcpy(frame.data, buffer, size);

            send_frame(frame);
        }
    }

    void update(const motor_interface::motor_command_t* commands, motor_interface::motor_state_t* status) override {
        for (uint8_t i = 0; i < n_ids_; ++i) {
            const uint8_t id = ids_[i];
            auto& driver = *drivers_.at(id);

            uint8_t tx_buffer[TX_PACKET_SIZE]{};

            const std::size_t tx_size = driver.encode(commands[i], tx_buffer, sizeof(tx_buffer));

            can_frame tx{};
            tx.can_id = id;
            tx.can_dlc = static_cast<__u8>(tx_size);
            
            std::memcpy(tx.data, tx_buffer, tx_size);
            send_frame(tx);

            // a missed reply keeps the previous status, only repeated misses count as a lost link; the thread keeps
            // sending and retrying, and the robot sees comm_lost() and holds its pose (same rule as UnitreeMaster)
            try {
                can_frame rx{};
                receive_frame(id, rx);

                driver.decode(rx.data, rx.can_dlc, status[i]);
                if (failures_[i] >= MAX_CONSECUTIVE_FAILURES) {
                    std::cerr << "[CubemarsMaster::update] id " << static_cast<int>(id) << ": link back." << std::endl;
                }
                failures_[i] = 0;
            } catch (const std::exception& e) {
                ++failures_[i];
                if (failures_[i] < MAX_CONSECUTIVE_FAILURES) {
                    std::cerr << "[CubemarsMaster::update] id " << static_cast<int>(id) << ": " << e.what() << std::endl;
                } else if (failures_[i] == MAX_CONSECUTIVE_FAILURES) {
                    std::cerr << "[CubemarsMaster::update] id " << static_cast<int>(id) << ": " << e.what()
                              << " - link LOST (" << MAX_CONSECUTIVE_FAILURES << " misses in a row), retrying." << std::endl;
                }
            }
        }
        bool lost = false;
        for (uint8_t i = 0; i < n_ids_; ++i) lost = lost || failures_[i] >= MAX_CONSECUTIVE_FAILURES;
        lost_.store(lost);
    }

    bool comm_lost() const override { return lost_.load(); }

    void shutdown() override {
        for (auto& [id, driver] : drivers_) {
            uint8_t buffer[TX_PACKET_SIZE]{};

            const std::size_t size = driver->disable(buffer, sizeof(buffer));

            can_frame frame{};
            frame.can_id = id;
            frame.can_dlc = static_cast<__u8>(size);

            std::memcpy(frame.data, buffer, size);

            send_frame(frame);
        }
    }

private:
    void send_frame(const can_frame& frame) {
        const ssize_t written = ::write(socket_, &frame, sizeof(frame));
        if (written != sizeof(frame)) throw std::runtime_error("[CubemarsMaster::send_frame] Failed to send CAN frame.");
    }

    // Waits for the reply of this motor until RX_TIMEOUT; frames of other IDs (a late reply of the previous motor)
    // are skipped.
    void receive_frame(uint8_t id, can_frame& frame) {
        const auto deadline = std::chrono::steady_clock::now() + RX_TIMEOUT;
        while (true) {
            const auto now = std::chrono::steady_clock::now();
            if (now >= deadline) throw std::runtime_error("[CubemarsMaster::receive_frame] timeout.");

            const auto remaining = std::chrono::duration_cast<std::chrono::nanoseconds>(deadline - now);
            timespec ts{};
            ts.tv_sec = static_cast<time_t>(remaining.count() / 1'000'000'000LL);
            ts.tv_nsec = static_cast<long>(remaining.count() % 1'000'000'000LL);

            pollfd pfd{};
            pfd.fd = socket_;
            pfd.events = POLLIN;

            const int ret = ::ppoll(&pfd, 1, &ts, nullptr);
            if (ret < 0) {
                if (errno == EINTR) continue;
                throw std::runtime_error("[CubemarsMaster::receive_frame] ppoll failed.");
            }
            if (ret == 0) throw std::runtime_error("[CubemarsMaster::receive_frame] timeout.");
            if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
                throw std::runtime_error("[CubemarsMaster::receive_frame] CAN socket error.");
            }

            const ssize_t received = ::read(socket_, &frame, sizeof(frame));

            if (received < 0) {
                if (errno == EINTR) continue;
                throw std::runtime_error("[CubemarsMaster::receive_frame] read failed.");
            }

            if (received != sizeof(frame)) continue;

            const uint32_t received_id = frame.can_id & CAN_SFF_MASK;
            if (received_id == id) return;
        }
    }

    std::string device_;

    int socket_{-1};

    int failures_[motor_interface::MAX_MOTORS]{};

    std::atomic<bool> lost_{false};
};

} // namespace cubemars

#endif // MOTOR_MASTER_CUBEMARS_MASTER_HPP_