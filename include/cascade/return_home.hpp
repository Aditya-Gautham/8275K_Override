#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include "cascade/estimator.hpp"

namespace cascade_home {
enum class Phase { Idle, Running, Completed, Overshot, Cancelled, TimedOut, SensorFault, BottomSwitchFault, WrongDirection };
enum class BottomContact { Unavailable, Open, Pressed };
inline BottomContact readBottomContact(int value, bool pressedHigh) {
    if (value != 0 && value != 1) return BottomContact::Unavailable;
    return (value == 1) == pressedHigh ? BottomContact::Pressed : BottomContact::Open;
}
struct Config {
    double targetHeightIn = 6;
    double toleranceIn = 0.5;
    double approachDistanceIn = 3;
    int travelMv = 12000;
    int approachMv = 3000;
    uint32_t timeoutMs = 10000;
    uint32_t maxFeedbackAgeMs = 100;
    // Direction-specific travel voltage (0 = use travelMv). Lets a route
    // raise at full speed and lower gently without a PID.
    int raiseMv = 0;
    int lowerMv = 0;
    int minVoltageMv = 0;
    int maxVoltageMv = 12000;
};
struct State {
    Phase phase = Phase::Idle;
    int commandMv = 0; // positive raises, negative lowers; adapter applies motor reversals
    bool active() const { return phase == Phase::Running; }
};

struct SwitchReturnConfig {
    double bottomIn;
    int downMv;
    int seatMv = 0;
    uint32_t seatMs = 0;
    double maxReferenceErrorIn = 1.25;
    uint32_t timeoutMs = 5000;
    uint32_t maxFeedbackAgeMs = 100;
};

// Driver B: fixed downward voltage, then one timed seat pulse after H
// closes during the move. P6 is a fault guard, not a motion controller.
class SwitchReturnController {
  public:
    explicit SwitchReturnController(SwitchReturnConfig config) : config_(config) {}

    void update(uint32_t now, bool enabled, bool manualOverride, bool request,
                const cascade_estimation::CascadeState& f, BottomContact bottom) {
        reachedBottom_ = false;
        state_.commandMv = 0;
        if (!enabled || manualOverride) { cancel(); return; }
        const bool starting = request && !state_.active();
        if (starting) {
            startedMs_ = now;
            seating_ = false;
            state_.phase = Phase::Running;
        }
        if (!state_.active()) return;
        if (!f.referenceValid || !f.heightValid || !f.externalConnected || !std::isfinite(f.heightIn) ||
            uint32_t(now - f.timestampMs) > config_.maxFeedbackAgeMs) {
            state_.phase = Phase::SensorFault;
            return;
        }
        const double remaining = f.heightIn - config_.bottomIn;
        if (bottom == BottomContact::Unavailable || remaining < -config_.maxReferenceErrorIn ||
            (bottom == BottomContact::Pressed && remaining > config_.maxReferenceErrorIn)) {
            state_.phase = Phase::BottomSwitchFault;
            return;
        }
        if (starting && bottom == BottomContact::Pressed) {
            reachedBottom_ = true; // Driver B may request matchload while already down.
            state_.phase = Phase::Completed; // No lift motion or seating pulse.
            return;
        }
        if (uint32_t(now - startedMs_) >= config_.timeoutMs) {
            state_.phase = Phase::TimedOut;
            return;
        }
        if (!seating_ && bottom == BottomContact::Pressed) {
            reachedBottom_ = true;
            seating_ = true;
            seatStartedMs_ = now; // First valid press; bounce cannot refresh it.
        }
        if (seating_ && uint32_t(now - seatStartedMs_) >= config_.seatMs) {
            state_.phase = Phase::Completed;
            return;
        }
        state_.commandMv = -std::clamp(seating_ ? config_.seatMv : config_.downMv, 0, 12000);
    }

    void cancel() {
        reachedBottom_ = false;
        if (state_.active()) state_.phase = Phase::Cancelled;
        state_.commandMv = 0;
    }
    State state() const { return state_; }
    bool reachedBottomThisUpdate() const { return reachedBottom_; }

  private:
    SwitchReturnConfig config_;
    State state_;
    uint32_t startedMs_ = 0;
    uint32_t seatStartedMs_ = 0;
    bool seating_ = false;
    bool reachedBottom_ = false;
};

// Nonblocking, hardware-independent return-to-start controller.
class Controller {
  public:
    explicit Controller(Config config = {}) : config_(config) {}
    void update(uint32_t now, bool enabled, bool manualOverride, bool request,
                const cascade_estimation::CascadeState& feedback) {
        state_.commandMv = 0;
        if (!enabled || manualOverride) { cancel(); return; }
        if (request && !state_.active()) {
            if (!valid(now, feedback)) { state_.phase = Phase::SensorFault; return; }
            startedMs_ = now;
            direction_ = feedback.heightIn < config_.targetHeightIn ? 1 : -1;
            state_.phase = Phase::Running;
        }
        if (!state_.active()) return;
        if (!valid(now, feedback)) { state_.phase = Phase::SensorFault; return; }
        if (uint32_t(now - startedMs_) >= config_.timeoutMs) {
            state_.phase = Phase::TimedOut;
            return;
        }
        const double error = config_.targetHeightIn - feedback.heightIn;
        // Stop at the first tolerance entry or crossing; never reverse to hunt.
        if (std::fabs(error) <= config_.toleranceIn) {
            state_.phase = Phase::Completed;
            return;
        }
        if (error * direction_ <= 0) { state_.phase = Phase::Overshot; return; }
        int travel = config_.travelMv;
        if (direction_ > 0 && config_.raiseMv > 0) travel = config_.raiseMv;
        if (direction_ < 0 && config_.lowerMv > 0) travel = config_.lowerMv;
        const int magnitude = std::fabs(error) <= config_.approachDistanceIn ? config_.approachMv : travel;
        state_.commandMv = direction_ * std::clamp(magnitude, config_.minVoltageMv, config_.maxVoltageMv);
    }
    void cancel() {
        if (state_.active()) state_.phase = Phase::Cancelled;
        state_.commandMv = 0;
    }
    State state() const { return state_; }

  private:
    bool valid(uint32_t now, const cascade_estimation::CascadeState& f) const {
        return config_.minVoltageMv >= 0 && config_.maxVoltageMv <= 12000 &&
               config_.minVoltageMv <= config_.maxVoltageMv &&
               f.referenceValid && f.heightValid && f.externalConnected &&
               std::isfinite(f.heightIn) && uint32_t(now - f.timestampMs) <= config_.maxFeedbackAgeMs;
    }
    Config config_;
    State state_;
    uint32_t startedMs_ = 0;
    int direction_ = -1;
};
inline const char* phaseName(Phase phase) {
    switch (phase) {
        case Phase::Idle: return "IDLE";
        case Phase::Running: return "RETURNING";
        case Phase::Completed: return "COMPLETE";
        case Phase::Overshot: return "OVERSHOT";
        case Phase::Cancelled: return "CANCELLED";
        case Phase::TimedOut: return "TIMEOUT";
        case Phase::SensorFault: return "SENSOR FAULT";
        case Phase::BottomSwitchFault: return "SWITCH FAULT";
        case Phase::WrongDirection: return "TARGET BELOW LIFT";
    }
    return "UNKNOWN";
}
} // namespace cascade_home
