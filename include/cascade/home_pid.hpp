#pragma once

#include <algorithm>
#include <cmath>
#include "cascade/return_home.hpp"

namespace cascade_home {
enum class PidStage { Coarse, Quick };
struct PidGains { double kP = 0, kI = 0, kD = 0; };
struct PidConfig {
    double targetHeightIn = 3.8;
    double toleranceIn = 0.5;
    double kP = 700; // mV / inch of height error
    double kI = 0;   // mV / (inch * second); initially disabled to avoid windup
    double kD = 200; // mV / (inch / second); opposes measured lift velocity
    double integralLimitMv = 800;
    int maxVoltageMv = 4000;
    double velocityFilterMs = 50;
    uint32_t timeoutMs = 10000;
    uint32_t maxFeedbackAgeMs = 100;
    int minVoltageMv = 0; // Floor for nonzero target-directed drive; never boost opposing damping.
    double quickDistanceIn = 0; // 0 disables staged gains; otherwise switch once at <= this remaining distance.
    PidGains quickGains {};
    int quickMinVoltageMv = -1; // -1 inherits minVoltageMv; otherwise QUICK's target-drive floor.
    int coarseVoltageMv = 0; // 0 uses coarse PID; positive holds this command magnitude until QUICK.
    bool descentOnly = false; // Hold instead of reversing for derivative braking or a low start.
    bool ascentOnly = false; // Reject lower targets and never command downward damping.
};

// Nonblocking height controller. No device access.
// First tolerance entry/crossing stops the request; no restart without a press.
class PidController {
  public:
    explicit PidController(PidConfig config = {}) : config_(config) {}
    void update(uint32_t now, bool enabled, bool manualOverride, bool request,
                const cascade_estimation::CascadeState& feedback) {
        state_.commandMv = 0;
        if (!enabled || manualOverride) { cancel(); return; }
        if (request && !state_.active()) {
            if (!valid(now, feedback)) { state_.phase = Phase::SensorFault; return; }
            if (config_.ascentOnly && feedback.heightIn > config_.targetHeightIn + config_.toleranceIn) {
                state_.phase = Phase::WrongDirection;
                return;
            }
            if (config_.descentOnly && feedback.heightIn <= config_.targetHeightIn + config_.toleranceIn) {
                state_.phase = Phase::Completed;
                return;
            }
            startedMs_ = previousMs_ = now;
            previousHeight_ = feedback.heightIn;
            velocity_ = integral_ = 0;
            direction_ = feedback.heightIn < config_.targetHeightIn ? 1 : -1;
            stage_ = config_.quickDistanceIn > 0 &&
                     std::fabs(config_.targetHeightIn - feedback.heightIn) <= config_.quickDistanceIn ?
                     PidStage::Quick : PidStage::Coarse;
            state_.phase = Phase::Running;
        }
        if (!state_.active()) return;
        if (!valid(now, feedback)) { state_.phase = Phase::SensorFault; return; }
        if (uint32_t(now - startedMs_) >= config_.timeoutMs) {
            state_.phase = Phase::TimedOut;
            return;
        }
        const double error = config_.targetHeightIn - feedback.heightIn;
        if (std::fabs(error) <= config_.toleranceIn) { state_.phase = Phase::Completed; return; }
        if (error * direction_ <= 0) { state_.phase = Phase::Overshot; return; }

        if (stage_ == PidStage::Coarse && config_.quickDistanceIn > 0 &&
            std::fabs(error) <= config_.quickDistanceIn) {
            stage_ = PidStage::Quick; // Latched until a fresh request; never bounce between gains.
            integral_ = 0; // Keep velocity, sample timestamp, direction and original timeout.
        }
        const PidGains gains = stage_ == PidStage::Quick ? config_.quickGains :
                              PidGains{config_.kP, config_.kI, config_.kD};

        const uint32_t elapsed = now - previousMs_;
        const double dt = elapsed / 1000.0;
        if (elapsed > config_.maxFeedbackAgeMs) { state_.phase = Phase::SensorFault; return; }
        if (elapsed != 0) {
            const double measuredVelocity = (feedback.heightIn - previousHeight_) / dt;
            const double alpha = elapsed / (config_.velocityFilterMs + elapsed);
            velocity_ += alpha * (measuredVelocity - velocity_);
            previousMs_ = now;
            previousHeight_ = feedback.heightIn;
        }
        if (stage_ == PidStage::Coarse && config_.coarseVoltageMv > 0) {
            integral_ = 0;
            state_.commandMv = direction_ * config_.coarseVoltageMv;
            return; // Track velocity above for QUICK, but do not run a far PID.
        }
        double nextIntegral = 0;
        if (gains.kI > 0) {
            const double limit = config_.integralLimitMv / gains.kI;
            nextIntegral = std::clamp(integral_ + error * dt, -limit, limit);
        }
        const double pd = gains.kP * error - gains.kD * velocity_;
        const double proposed = pd + gains.kI * nextIntegral;
        // Do not build integral that pushes an already saturated output harder.
        if ((proposed > config_.maxVoltageMv && error > 0) ||
            (proposed < -config_.maxVoltageMv && error < 0)) nextIntegral = integral_;
        integral_ = nextIntegral;
        const double output = pd + gains.kI * integral_;
        if (!std::isfinite(output)) { state_.phase = Phase::SensorFault; return; }
        const double ceiling = config_.descentOnly ? 0.0 : double(config_.maxVoltageMv);
        const double floor = config_.ascentOnly ? 0.0 : -double(config_.maxVoltageMv);
        double limited = std::clamp(output, floor, ceiling);
        const int minimum = stage_ == PidStage::Quick && config_.quickMinVoltageMv >= 0 ?
                            config_.quickMinVoltageMv : config_.minVoltageMv;
        if (limited * direction_ > 0 && std::fabs(limited) < minimum)
            limited = std::copysign(double(minimum), limited);
        state_.commandMv = int(std::lround(limited));
    }
    void cancel() {
        if (state_.active()) state_.phase = Phase::Cancelled;
        state_.commandMv = 0;
        integral_ = velocity_ = 0;
    }
    State state() const { return state_; }
    PidStage stage() const { return stage_; }

  private:
    bool valid(uint32_t now, const cascade_estimation::CascadeState& feedback) const {
        return feedback.referenceValid && feedback.heightValid && feedback.externalConnected &&
               std::isfinite(feedback.heightIn) && uint32_t(now - feedback.timestampMs) <= config_.maxFeedbackAgeMs &&
               std::isfinite(config_.targetHeightIn) && std::isfinite(config_.toleranceIn) && config_.toleranceIn >= 0 &&
               std::isfinite(config_.kP) && config_.kP >= 0 && std::isfinite(config_.kI) && config_.kI >= 0 &&
               std::isfinite(config_.kD) && config_.kD >= 0 && std::isfinite(config_.integralLimitMv) &&
               config_.integralLimitMv >= 0 && config_.maxVoltageMv >= 0 && config_.maxVoltageMv <= 12000 &&
               !(config_.ascentOnly && config_.descentOnly) &&
               config_.minVoltageMv >= 0 && config_.minVoltageMv <= config_.maxVoltageMv &&
               config_.quickMinVoltageMv >= -1 && config_.quickMinVoltageMv <= config_.maxVoltageMv &&
               config_.coarseVoltageMv >= 0 && config_.coarseVoltageMv <= config_.maxVoltageMv &&
               std::isfinite(config_.quickDistanceIn) && config_.quickDistanceIn >= 0 &&
               std::isfinite(config_.quickGains.kP) && config_.quickGains.kP >= 0 &&
               std::isfinite(config_.quickGains.kI) && config_.quickGains.kI >= 0 &&
               std::isfinite(config_.quickGains.kD) && config_.quickGains.kD >= 0 &&
               std::isfinite(config_.velocityFilterMs) && config_.velocityFilterMs >= 0 && config_.timeoutMs > 0;
    }
    PidConfig config_;
    State state_;
    PidStage stage_ = PidStage::Coarse;
    uint32_t startedMs_ = 0, previousMs_ = 0;
    double previousHeight_ = 0, velocity_ = 0, integral_ = 0;
    int direction_ = -1;
};
} // namespace cascade_home
