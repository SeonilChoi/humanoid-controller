#ifndef ESTIMATION_FOOT_CONTACT_HPP_
#define ESTIMATION_FOOT_CONTACT_HPP_

// Foot contact from an IMU on the foot, for a robot without contact sensors. For recording and offline checks:
// nothing in the control path or the policy input uses it.
// Pure (no clock, no I/O), so tests/test_foot_contact.cpp checks it on any PC.
//
// Rule: a foot on the ground does not move. The foot is 'still' while its angular rate is small and its
// acceleration is close to gravity alone; it is in contact after it stayed still for still_time, and in swing
// again after it moved for release_time. Two events are reported next to the state:
//   impact  the acceleration left gravity by more than impact_accel (a touchdown, or a knock)
//   slip    in contact, the angular rate is above slip_gyro but the foot does not count as moving (a foot that
//           lifts off goes past the moving limits and is not a slip)
// What an IMU cannot tell: a foot moving at constant velocity without turning also looks still. still_time has to
// be longer than such a phase of the swing; compare the result with the gait clock and the motor currents before
// trusting it. A gap in the samples (max_gap) makes the state unknown until the rule decides again.

#include <cmath>
#include <stdexcept>

namespace estimation {

struct FootContactLimits {
    double still_gyro;      // rad/s: below it (and still_accel) the foot is still
    double still_accel;     // m/s^2: | |a| - g | below it
    double still_time;      // s of stillness before contact
    double moving_gyro;     // rad/s: above it (or moving_accel) the foot moves; > still_gyro
    double moving_accel;    // m/s^2: | |a| - g | above it; > still_accel
    double release_time;    // s of movement before swing
    double impact_accel;    // m/s^2: | |a| - g | above it is an impact
    double slip_gyro;       // rad/s: in contact, above it (and not moving) is a slip; still_gyro < it <= moving_gyro
    double max_gap;         // s between samples before the state is unknown
};

enum class FootState { kUnknown, kSwing, kContact };

struct FootContactOutput {
    FootState state{FootState::kUnknown};
    bool impact{false};          // this sample started an impact
    bool slip{false};            // this sample is a slip
    bool touchdown{false};       // this sample confirmed contact
    double touchdown_time{0.0};  // with touchdown: the impact that led to it, else when the foot became still
    double accel_deviation{0.0}; // | |a| - g |, m/s^2
    double gyro_norm{0.0};       // rad/s
};

class FootContact {
public:
    static constexpr double kGravity = 9.80665;

    explicit FootContact(const FootContactLimits& limits) : limits_(limits) {
        const FootContactLimits& l = limits_;
        const bool ok = l.still_gyro > 0.0 && l.still_accel > 0.0 && l.still_time >= 0.0 &&
                        l.moving_gyro > l.still_gyro && l.moving_accel > l.still_accel && l.release_time >= 0.0 &&
                        l.impact_accel > 0.0 && l.slip_gyro > l.still_gyro && l.slip_gyro <= l.moving_gyro &&
                        l.max_gap > 0.0;
        if (!ok) throw std::invalid_argument("[FootContact] Invalid limits.");
    }

    // time: s, increasing. gyro: rad/s. accel: m/s^2 with gravity (a foot at rest reads about 9.81 in norm).
    FootContactOutput update(double time, const double gyro[3], const double accel[3]) {
        FootContactOutput out;
        out.gyro_norm = std::sqrt(gyro[0] * gyro[0] + gyro[1] * gyro[1] + gyro[2] * gyro[2]);
        out.accel_deviation =
            std::abs(std::sqrt(accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2]) - kGravity);

        const bool valid = std::isfinite(out.gyro_norm) && std::isfinite(out.accel_deviation);

        if (!valid || !has_last_ || time <= last_time_ || time - last_time_ > limits_.max_gap) {
            state_ = FootState::kUnknown;
            still_since_ = moving_since_ = -1.0;
            in_impact_ = false;
            has_impact_ = false;
        }

        has_last_ = valid;
        last_time_ = time;
        out.state = state_;
        if (!valid) return out;

        const bool still = out.gyro_norm < limits_.still_gyro && out.accel_deviation < limits_.still_accel;
        const bool moving = out.gyro_norm > limits_.moving_gyro || out.accel_deviation > limits_.moving_accel;

        const bool above = out.accel_deviation > limits_.impact_accel;
        if (above && !in_impact_) {
            out.impact = true;
            has_impact_ = true;
            impact_time_ = time;
        }
        in_impact_ = above;

        if (still) {
            if (still_since_ < 0.0) still_since_ = time;
        } else {
            still_since_ = -1.0;
        }

        if (moving) {
            if (moving_since_ < 0.0) moving_since_ = time;
        } else {
            moving_since_ = -1.0;
        }

        if (state_ != FootState::kContact) {
            if (still_since_ >= 0.0 && time - still_since_ >= limits_.still_time) {
                state_ = FootState::kContact;
                out.touchdown = true;
                // An impact shortly before the foot became still is the touchdown itself.
                const bool from_impact =
                    has_impact_ && impact_time_ <= still_since_ && still_since_ - impact_time_ <= limits_.still_time;
                out.touchdown_time = from_impact ? impact_time_ : still_since_;
                has_impact_ = false;
            } else if (state_ == FootState::kUnknown && moving_since_ >= 0.0 &&
                       time - moving_since_ >= limits_.release_time) {
                state_ = FootState::kSwing;
            }
        } else {
            if (moving_since_ >= 0.0 && time - moving_since_ >= limits_.release_time) {
                state_ = FootState::kSwing;
                has_impact_ = false;
            } else if (!moving && out.gyro_norm > limits_.slip_gyro) {
                out.slip = true;
            }
        }

        out.state = state_;
        return out;
    }

    FootState state() const { return state_; }

private:
    FootContactLimits limits_;
    FootState state_{FootState::kUnknown};
    bool has_last_{false};
    double last_time_{0.0};
    double still_since_{-1.0};
    double moving_since_{-1.0};
    bool in_impact_{false};
    bool has_impact_{false};
    double impact_time_{0.0};
};

inline const char* to_string(FootState state) {
    switch (state) {
        case FootState::kSwing:
            return "swing";
        case FootState::kContact:
            return "contact";
        default:
            return "unknown";
    }
}

} // namespace estimation

#endif // ESTIMATION_FOOT_CONTACT_HPP_
