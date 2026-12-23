#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>

namespace robot::subsystems::claw_pid {
struct Config {
    float kp; // mV/degree
    float ki; // mV/(degree * second)
    float kd; // mV/(degree/second)
    int maxIntegralMv;
    float settleSpeedDegPerSec;
    uint32_t velocityFilterMs;
    uint32_t settleMs;
    uint32_t timeoutMs;
    uint32_t maxSampleGapMs;

    bool valid() const {
        const auto gain = [](float value) { return value >= 0 && value <= 12000; };
        return gain(kp) && kp > 0 && gain(ki) && gain(kd) && maxIntegralMv >= 0 && maxIntegralMv <= 12000 &&
               settleSpeedDegPerSec > 0 && std::isfinite(settleSpeedDegPerSec) &&
               settleMs > 0 && timeoutMs > settleMs && maxSampleGapMs > 0;
    }
};

enum class Phase { Seeking, Settling, Settled, TimedOut };
struct Output { Phase phase; int voltageMv = 0; };
struct Goal {
    int targetCdeg;
    int toleranceCdeg;
    int maxMv;
};

// Inputs are signed centidegrees on the claw's working arc through zero.
// No minimum voltage, current trip, or motor brake switching while seeking.
class Controller {
  public:
    explicit Controller(Config config) : config_(config) {}

    void start(uint32_t now, int angleCdeg, Goal goal) {
        startedAt_ = sampledAt_ = now;
        previousAngleCdeg_ = angleCdeg;
        goal_ = goal;
        velocity_ = integralMv_ = 0;
        settledSince_.reset();
    }

    Output update(uint32_t now, int angleCdeg) {
        if (uint32_t(now - startedAt_) >= config_.timeoutMs) return {Phase::TimedOut};
        const uint32_t gap = now - sampledAt_;
        float dt = 0;
        if (gap) {
            if (gap <= config_.maxSampleGapMs) {
                dt = float(gap) / 1000;
                const int delta = angleCdeg - previousAngleCdeg_;
                const float measured = float(delta > 18000 ? delta - 36000 : delta < -18000 ? delta + 36000 : delta)
                                     / (100 * dt);
                const float blend = float(gap) / (float(gap) + config_.velocityFilterMs);
                velocity_ += blend * (measured - velocity_);
            } else {
                // A delayed sample cannot prove the claw stayed settled.
                velocity_ = 0;
                settledSince_.reset();
            }
            previousAngleCdeg_ = angleCdeg;
            sampledAt_ = now;
        }

        const int errorCdeg = goal_.targetCdeg - angleCdeg;
        const float error = float(errorCdeg) / 100;
        const bool inBand = std::abs(errorCdeg) <= goal_.toleranceCdeg;
        if (inBand && std::abs(velocity_) <= config_.settleSpeedDegPerSec) {
            if (!settledSince_) settledSince_ = now;
            if (uint32_t(now - *settledSince_) >= config_.settleMs) return {Phase::Settled};
        } else {
            settledSince_.reset();
        }

        // D uses measured angular speed, so changing targets cannot cause a derivative kick.
        const float pd = config_.kp * error - config_.kd * velocity_;
        const float cap = float(goal_.maxMv);
        if (inBand) {
            integralMv_ /= 1 + dt / .1f; // Let the friction-compensation bias decay near target.
        } else {
            const float iCap = float(config_.maxIntegralMv);
            const float next = std::clamp(integralMv_ + config_.ki * error * dt, -iCap, iCap);
            const float candidate = pd + next;
            if (std::abs(candidate) <= cap || candidate * error < 0) integralMv_ = next;
        }
        const auto mv = int(std::lround(std::clamp(pd + integralMv_, -cap, cap)));
        return {settledSince_ ? Phase::Settling : Phase::Seeking, mv};
    }

  private:
    Config config_;
    uint32_t startedAt_ = 0, sampledAt_ = 0;
    int previousAngleCdeg_ = 0;
    Goal goal_{};
    float velocity_ = 0, integralMv_ = 0;
    std::optional<uint32_t> settledSince_;
};
} // namespace robot::subsystems::claw_pid
