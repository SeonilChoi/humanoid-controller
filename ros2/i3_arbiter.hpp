#ifndef HUMANOID_CONTROLLER_I3_ARBITER_HPP_
#define HUMANOID_CONTROLLER_I3_ARBITER_HPP_

// I3 command rules of the controller (same rules as humanoid-sim humanoid_sim_link/arbiter.py), without ROS so the
// host tests cover them. Times are seconds on a steady clock.
//   - A command is taken only in autonomous mode, with no stop, from the same message major version, with a fresh
//     commander heartbeat, request NONE / WALK / STAND and valid_for > 0. Others are ignored (ESTOP, DOCK, ... too:
//     the emergency stop is the hardware chain).
//   - Continuous values expire after valid_for: walking then switches to stand (walk at speed 0 is not a stop), a
//     stand pose returns to zero.
//   - Commander heartbeat lost for watchdog_timeout: zero command and stand (watchdog_tripped). No heartbeat yet:
//     commands are refused.
//   - Leaving autonomous mode or a stop: zero command and stand.
//   - Messages carry their send time. A command or heartbeat older than max_message_age (or stamped that far in the
//     future) is dropped, and the remaining valid_for is shortened by the age. This needs the sender's clock and this
//     computer's clock to agree (NTP / chrony); with clocks apart every command is refused, which is the safe side.
// Differences to the simulator: a command is refused until the first commander heartbeat has arrived, and the
// simulator does not check the message age.

#include <array>
#include <cstdint>

namespace humanoid_controller {

struct I3Command {
    uint16_t major{0};
    uint32_t seq{0};
    uint8_t request{0};
    double vx{0.0}, vy{0.0}, wz{0.0};
    double dz{0.0}, roll{0.0}, pitch{0.0}, yaw{0.0};
    double valid_for{0.0};
    double age{0.0};   // s between the sender's stamp and reception (receiver wall clock - stamp)
};

struct I3Target {
    static constexpr uint8_t kWalk = 1;    // JoyCommand REQUEST_WALK
    static constexpr uint8_t kStand = 2;   // JoyCommand REQUEST_STAND

    uint8_t policy{kStand};
    std::array<double, 3> walk{};      // vx, vy, wz
    std::array<double, 4> stand{};     // dz, roll, pitch, yaw
    uint32_t command_seq{0};           // accepted command behind this target
    uint64_t revision{0};              // +1 on every change
};

class I3Arbiter {
public:
    static constexpr uint8_t kRequestNone = 0;

    // max_message_age <= 0 turns the age check off (tests of the other rules, a link without stamps)
    I3Arbiter(uint16_t major, double watchdog_timeout, double max_message_age = 0.0)
        : major_(major), watchdog_timeout_(watchdog_timeout), max_message_age_(max_message_age) {}

    void on_heartbeat(double now, uint16_t major, double age = 0.0) {
        if (major != major_) return;
        if (too_old(age)) {
            ++stale_;
            return;
        }
        last_heartbeat_ = now;
    }

    // Robot side, every control tick before tick(): leaving autonomous mode or a stop drops the target to stand.
    void set_robot_state(bool autonomous, bool stopped) {
        if ((!autonomous && autonomous_) || (stopped && !stopped_)) set_target(I3Target::kStand, {}, {});
        autonomous_ = autonomous;
        stopped_ = stopped;
    }

    // Returns true when the command was accepted.
    bool on_command(double now, const I3Command& c) {
        if (c.major == major_ && too_old(c.age)) {
            ++stale_;
            ++ignored_;
            return false;
        }
        const double remaining = c.valid_for - (max_message_age_ > 0.0 && c.age > 0.0 ? c.age : 0.0);
        if (c.major != major_ || !autonomous_ || stopped_ || !heartbeat_fresh(now)) {
            ++ignored_;
            return false;
        }
        if ((c.request != kRequestNone && c.request != I3Target::kWalk && c.request != I3Target::kStand) ||
            !(c.valid_for > 0.0) || !(remaining > 0.0)) {
            ++ignored_;
            return false;
        }
        last_command_seq_ = c.seq;
        watchdog_tripped_ = false;
        const uint8_t policy = c.request == kRequestNone ? target_.policy : c.request;
        target_.command_seq = c.seq;
        if (policy == I3Target::kWalk) {
            set_target(I3Target::kWalk, {c.vx, c.vy, c.wz}, {});
            walk_until_ = now + remaining;
        } else {
            set_target(I3Target::kStand, {}, {c.dz, c.roll, c.pitch, c.yaw});
            pose_until_ = now + remaining;
        }
        return true;
    }

    const I3Target& tick(double now) {
        if (have_heartbeat() && !heartbeat_fresh(now) && !watchdog_tripped_) {
            watchdog_tripped_ = true;
            if (target_.policy != I3Target::kStand || target_.stand != std::array<double, 4>{}) {
                set_target(I3Target::kStand, {}, {});
            }
        }
        if (target_.policy == I3Target::kWalk && now >= walk_until_) set_target(I3Target::kStand, {}, {});
        if (target_.policy == I3Target::kStand && target_.stand != std::array<double, 4>{} && now >= pose_until_) {
            set_target(I3Target::kStand, {}, {});
        }
        return target_;
    }

    const I3Target& target() const { return target_; }

    uint32_t last_command_seq() const { return last_command_seq_; }

    bool watchdog_tripped() const { return watchdog_tripped_; }

    uint32_t ignored() const { return ignored_; }

    // commands and heartbeats dropped for their age
    uint32_t stale() const { return stale_; }

private:
    bool heartbeat_fresh(double now) const {
        return have_heartbeat() && now - last_heartbeat_ <= watchdog_timeout_;
    }

    bool have_heartbeat() const { return last_heartbeat_ > -1.0e300; }

    bool too_old(double age) const {
        return max_message_age_ > 0.0 && !(age <= max_message_age_ && age >= -max_message_age_);
    }

    void set_target(uint8_t policy, const std::array<double, 3>& walk, const std::array<double, 4>& stand) {
        target_.policy = policy;
        target_.walk = walk;
        target_.stand = stand;
        ++target_.revision;
    }

    const uint16_t major_;
    const double watchdog_timeout_;
    const double max_message_age_;
    bool autonomous_{false};
    bool stopped_{false};
    I3Target target_{};
    double last_heartbeat_{-1.0e308};
    double walk_until_{0.0};
    double pose_until_{0.0};
    uint32_t last_command_seq_{0};
    bool watchdog_tripped_{false};
    uint32_t ignored_{0};
    uint32_t stale_{0};
};

} // namespace humanoid_controller

#endif // HUMANOID_CONTROLLER_I3_ARBITER_HPP_
