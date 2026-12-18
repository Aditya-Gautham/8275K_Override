#pragma once

#include <array>
#include "cascade/return_home.hpp"

namespace cascade_home {
struct SwitchHoming {
    bool enabled = false; // The host baseline still uses encoder-only completion.
    double marginIn = 1.4;
    double approachDecelIps2 = 110;
    double nearBottomDecelIps2 = 2.0;
    double lookaheadS = .040;
    double maxReferenceErrorIn = 1.25;
    uint32_t noProgressMs = 70;
};
struct LqrConfig {
    double targetHeightIn;
    double toleranceIn;
    double kHeight; // Desired steady downward speed per inch of error
    double kVelocity; // Feedback on measured downward speed
    std::array<double, 3> downSpeedsIps; // 6, 8, 12 V, in that order
    uint32_t timeoutMs = 5000;
    uint32_t maxFeedbackAgeMs = 100;
    SwitchHoming homing {};
};

// Driver Y only. Positive speed means down internally; published voltage is
// negative. No powered reversal, no actuator ownership and no resumption.
class LqrController {
  public:
    explicit LqrController(LqrConfig config) : config_(config) {}

    void update(uint32_t now, bool enabled, bool manualOverride, bool request,
                const cascade_estimation::CascadeState& f,
                BottomContact bottom = BottomContact::Unavailable) {
        state_.commandMv = 0;
        if (!enabled) { cancel(); return; }
        if (!valid(now, f)) {
            count_ = head_ = 0;
            if (manualOverride) cancel();
            else if (request || state_.active()) state_.phase = Phase::SensorFault;
            return;
        }
        const double downSpeed = observe(f.timestampMs, f.heightIn);
        if (manualOverride) {
            if (state_.active()) state_.phase = Phase::Cancelled;
            return;
        }

        const double remaining = f.heightIn - config_.targetHeightIn;
        const auto& home = config_.homing;
        const bool switched = home.enabled;
        if (request && !state_.active()) {
            if (!switched && remaining <= config_.toleranceIn) { state_.phase = Phase::Completed; return; }
            started_ = progressAt_ = previousTick_ = now;
            progressHeight_ = f.heightIn;
            assistMv_ = 0;
            state_.phase = Phase::Running;
        }
        if (!state_.active()) return;
        if (switched) {
            // The first assertion removes all power, even with an implausible
            // reading. Bounce cannot resume this request.
            if (bottom == BottomContact::Pressed) {
                state_.phase = remaining <= home.maxReferenceErrorIn ? Phase::Completed : Phase::BottomSwitchFault;
                return;
            }
            if (bottom != BottomContact::Open || remaining < -home.maxReferenceErrorIn) {
                state_.phase = Phase::BottomSwitchFault;
                return;
            }
        }
        if (uint32_t(now - started_) >= config_.timeoutMs) { state_.phase = Phase::TimedOut; return; }
        if (!switched && remaining <= config_.toleranceIn) {
            state_.phase = remaining < -config_.toleranceIn ? Phase::Overshot : Phase::Completed;
            return;
        }

        const auto dtMs = std::min(uint32_t(50), uint32_t(now - previousTick_));
        previousTick_ = now;
        double desiredSpeed = config_.kHeight * remaining - config_.kVelocity * downSpeed;
        if (switched) {
            // Taper the allowed speed continuously. The lower guard provides
            // enough remaining distance to seek the switch even if P6 reads
            // bottom early; it is not an alternate successful endpoint.
            const double seekDistance = std::max(0., remaining + home.maxReferenceErrorIn);
            const double projected = remaining - home.lookaheadS * std::max(0., downSpeed);
            const double limit = std::sqrt(2 * (home.nearBottomDecelIps2 * seekDistance +
                home.approachDecelIps2 * std::max(0., projected - home.marginIn)));
            const double speed = std::min(limit, config_.kHeight * seekDistance / (1 + config_.kVelocity));
            desiredSpeed = speed + config_.kVelocity * (speed - downSpeed);
        }
        if (!std::isfinite(desiredSpeed)) { state_.phase = Phase::SensorFault; return; }
        // Reserve room for command-off latency and the P6 feedback window.
        // Hold instead of commanding an upward braking voltage.
        if (desiredSpeed <= 0 || (!switched && downSpeed * 0.045 >= remaining)) {
            progressAt_ = now;
            progressHeight_ = f.heightIn;
            return;
        }
        // Use net progress, not a single computed speed, to distinguish slow
        // creep from useful motion without letting noisy P6 ticks reset it.
        if (f.heightIn <= progressHeight_ - (switched ? .10 : .18)) {
            progressAt_ = now;
            progressHeight_ = f.heightIn;
        } else if (desiredSpeed < config_.downSpeedsIps[0] &&
                   uint32_t(now - progressAt_) >= (switched ? home.noProgressMs : 150)) {
            // Sub-6 V response with the bands is unknown. Learn only during a
            // commanded, stalled descent; reset the assist on each Y press.
            assistMv_ = std::min(4500, assistMv_ + 7 * int(dtMs));
        }
        state_.commandMv = -int(std::lround(voltageMv(desiredSpeed)));
    }

    void cancel() {
        if (state_.active()) state_.phase = Phase::Cancelled;
        state_.commandMv = 0;
        count_ = head_ = 0;
    }
    State state() const { return state_; }

  private:
    bool valid(uint32_t now, const cascade_estimation::CascadeState& f) const {
        return f.referenceValid && f.heightValid && f.externalConnected &&
               std::isfinite(f.heightIn) && uint32_t(now - f.timestampMs) <= config_.maxFeedbackAgeMs;
    }
    double observe(uint32_t stamp, double height) {
        // Four 10 ms polls span 30 ms. Use real timestamps; repeated P6 values
        // are legitimate between the sensor's nominal 20 ms updates.
        if (count_ && uint32_t(stamp - samples_[(head_ + 3) % 4].time) > config_.maxFeedbackAgeMs)
            count_ = head_ = 0;
        samples_[head_] = {stamp, height};
        head_ = (head_ + 1) % 4;
        count_ = std::min(count_ + 1, 4u);
        const auto& oldest = samples_[(head_ + 4 - count_) % 4];
        const auto span = uint32_t(stamp - oldest.time);
        return span ? 1000 * (oldest.height - height) / span : 0;
    }
    double voltageMv(double speed) const {
        const auto& s = config_.downSpeedsIps;
        if (speed <= s[0]) return assistMv_ + (6000 - assistMv_) * speed / s[0];
        if (speed <= s[1]) return 6000 + 2000 * (speed - s[0]) / (s[1] - s[0]);
        if (speed < s[2]) return 8000 + 4000 * (speed - s[1]) / (s[2] - s[1]);
        return 12000;
    }
    struct Sample { uint32_t time; double height; };
    LqrConfig config_;
    State state_;
    std::array<Sample, 4> samples_ {};
    unsigned head_ = 0, count_ = 0;
    uint32_t started_ = 0, previousTick_ = 0, progressAt_ = 0;
    double progressHeight_ = 0;
    int assistMv_ = 0;
};
} // namespace cascade_home
