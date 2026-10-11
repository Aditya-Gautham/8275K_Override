#include "cascade/estimator.hpp"

#include <cmath>
#include <algorithm>

namespace cascade_estimation {

void Estimator::initializeAtBottom() {
    state_ = {};
    havePrevious_ = false;
    samples_ = 0;
    slackPosition_ = 0;
    effectiveDegrees_ = 0;
}

void Estimator::loseReference() {
    state_.reference = ReferenceStatus::Lost;
    state_.referenceValid = false;
    havePrevious_ = false;
    samples_ = 0;
}

void Estimator::update(const Inputs& input) {
    state_.timestampMs = input.timestampMs;
    state_.portConflict = input.portConflict;
    state_.externalConnected = input.externalConnected;
    state_.geometryValid = std::isfinite(config_.inchesPerExternalRevolution) &&
                           config_.inchesPerExternalRevolution > 0 &&
                           std::isfinite(config_.slackDegrees) && config_.slackDegrees >= 0 &&
                           std::isfinite(config_.extensionCompensationIn) && config_.extensionCompensationIn >= 0 &&
                           (config_.externalSign == 1 || config_.externalSign == -1);
    state_.extensionValid = state_.heightValid = state_.speedValid = false;
    state_.extensionIn = state_.heightIn = state_.speedIps = unavailable;
    state_.externalDegrees = unavailable;

    const bool extOk = !input.portConflict && input.externalConnected && input.externalValid &&
                       std::isfinite(input.externalDegrees);
    if (!extOk) {
        if (state_.reference == ReferenceStatus::Ready) loseReference();
        return;
    }
    if (state_.reference == ReferenceStatus::Lost) return; // explicit bottom reference required
    if (state_.reference == ReferenceStatus::Pending) {
        externalZero_ = input.externalDegrees;
        state_.reference = ReferenceStatus::Ready;
        state_.referenceValid = true;
    }

    if (havePrevious_) {
        const uint32_t elapsed = input.timestampMs - previousTime_;
        // Repeated/backward times must not enter velocity or displacement history.
        if (elapsed == 0 || elapsed > 0x7fffffffu) return;
        if (elapsed > 250 || std::fabs(input.externalDegrees - previousExternal_) >
                                 config_.maxExternalDegreesPerSecond * elapsed / 1000.0 + 0.5) {
            state_.discontinuity = true;
            loseReference();
            return;
        }
    }
    const double delta = havePrevious_ ?
        (input.externalDegrees - previousExternal_) * config_.externalSign : 0;
    previousExternal_ = input.externalDegrees;
    previousTime_ = input.timestampMs;
    havePrevious_ = true;
    state_.externalDegrees = (input.externalDegrees - externalZero_) * config_.externalSign;
    if (!state_.geometryValid) return;
    // Move through the mechanical play before moving the carriage. Partial
    // reversals retrace this gap instead of restarting a fresh slack allowance.
    const double nextSlack = std::clamp(slackPosition_ + delta, 0.0, config_.slackDegrees);
    effectiveDegrees_ += delta - (nextSlack - slackPosition_);
    if (!config_.allowNegativeExtension) effectiveDegrees_ = std::max(0.0, effectiveDegrees_);
    slackPosition_ = nextSlack;
    state_.extensionIn = effectiveDegrees_ / 360 * config_.inchesPerExternalRevolution;
    // Keep bottom at zero extension; subtract the string-slack/mechanical-play allowance above it.
    // Do not add a new dead zone at each direction change. Negative debug travel
    // remains signed and uncompensated.
    if (state_.extensionIn >= 0)
        state_.extensionIn = std::max(0.0, state_.extensionIn - config_.extensionCompensationIn);
    state_.extensionValid = true;
    state_.lastValidExtensionIn = state_.extensionIn;
    state_.lastValidExtensionMs = input.timestampMs;
    if (std::isfinite(config_.bottomHeightIn)) {
        state_.heightIn = config_.bottomHeightIn + state_.extensionIn;
        state_.heightValid = true;
    }
    // Retain a sample bracketing the start of the rolling 100 ms window.
    while (samples_ > 1 && input.timestampMs - window_[1].time >= 100) {
        for (int i = 1; i < samples_; ++i) window_[i - 1] = window_[i];
        --samples_;
    }
    if (samples_ == static_cast<int>(window_.size())) {
        for (int i = 1; i < samples_; ++i) window_[i - 1] = window_[i];
        --samples_;
    }
    window_[samples_++] = {input.timestampMs, state_.extensionIn};
    if (samples_ >= 2) {
        const uint32_t span = input.timestampMs - window_[0].time;
        if (span >= 100) {
            state_.speedIps = (state_.extensionIn - window_[0].extension) * 1000.0 / span;
            state_.speedValid = true;
        }
    }
}

} // namespace cascade_estimation
