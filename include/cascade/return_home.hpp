#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include "cascade/estimator.hpp"

namespace cascade_home {
enum class Phase { Idle, Running, Completed, Overshot, Cancelled, TimedOut, SensorFault };
struct Config {
    double targetHeightIn = 6;
    double toleranceIn = 0.5;
    double approachDistanceIn = 3;
    int travelMv = 12000;
    int approachMv = 3000;
    uint32_t timeoutMs = 10000;
    uint32_t maxFeedbackAgeMs = 100;
    // Proportional mode (kP > 0): command = kP * |error| in mV, clamped to
    // [minMv, travelMv]. Replaces the travel/approach step. kP = 0 keeps the
    // two-speed behaviour above.
    double kP = 0; // mV per inch of error
    int minMv = 0; // floor so the lift never stalls short of the target
};
struct State {
    Phase phase = Phase::Idle;
    int commandMv = 0; // positive raises, negative lowers; adapter applies motor reversals
    bool active() const { return phase == Phase::Running; }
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
        if (config_.kP > 0) {
            const double mv = std::fabs(error) * config_.kP;
            state_.commandMv = direction_ * int(std::min(double(config_.travelMv), std::max(double(config_.minMv), mv)));
        } else {
            state_.commandMv = direction_ * (std::fabs(error) <= config_.approachDistanceIn ?
                                            config_.approachMv : config_.travelMv);
        }
    }
    void cancel() {
        if (state_.active()) state_.phase = Phase::Cancelled;
        state_.commandMv = 0;
    }
    State state() const { return state_; }

  private:
    bool valid(uint32_t now, const cascade_estimation::CascadeState& f) const {
        return f.referenceValid && f.heightValid && f.externalConnected &&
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
    }
    return "UNKNOWN";
}
} // namespace cascade_home
