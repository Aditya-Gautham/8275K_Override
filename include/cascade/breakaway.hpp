#pragma once

#include "cascade/home_pid.hpp"

// Lift-only bench test. This controller produces commands, never writes motors.
namespace cascade_breakaway {
enum class Phase {
    Idle, LowRest, RampUp, UpHold, Transfer, HighRest, RampDown, Complete,
    NoBreakaway, Unstable, Limit, TransferFault, SensorFault, TimedOut, Cancelled
};
inline const char* phaseName(Phase phase) {
    switch (phase) {
        case Phase::Idle: return "IDLE";
        case Phase::LowRest: return "BREAKAWAY_LOW_REST";
        case Phase::RampUp: return "BREAKAWAY_UP_RAMP";
        case Phase::UpHold: return "BREAKAWAY_UP_FOUND";
        case Phase::Transfer: return "BREAKAWAY_PID_RAISE";
        case Phase::HighRest: return "BREAKAWAY_HIGH_REST";
        case Phase::RampDown: return "BREAKAWAY_DOWN_RAMP";
        case Phase::Complete: return "BREAKAWAY_COMPLETE";
        case Phase::NoBreakaway: return "BREAKAWAY_NO_MOTION";
        case Phase::Unstable: return "BREAKAWAY_UNSTABLE";
        case Phase::Limit: return "BREAKAWAY_LIMIT";
        case Phase::TransferFault: return "BREAKAWAY_TRANSFER_FAULT";
        case Phase::SensorFault: return "BREAKAWAY_SENSOR_FAULT";
        case Phase::TimedOut: return "BREAKAWAY_TIMEOUT";
        case Phase::Cancelled: return "BREAKAWAY_CANCELLED";
    }
    return "UNKNOWN";
}

inline constexpr int stepMv = 250, ceilingMv = 6000;
inline constexpr uint32_t stepMs = 140, confirmMs = 40, restMs = 350, timeoutMs = 14000;
inline constexpr double heightThresholdIn = 0.12, shaftThresholdDeg = 2.0;
inline constexpr double riseIn = 30.0, maxRampTravelIn = 1.25;

struct State {
    Phase phase = Phase::Idle;
    int commandMv = 0;
    int upMv = 0, downMv = 0, upShaftMv = 0, downShaftMv = 0; // 0 means no result
    double targetIn = cascade_estimation::unavailable;
    bool active() const {
        return phase >= Phase::LowRest && phase <= Phase::RampDown;
    }
};

class Controller {
  public:
    // Use the caller's existing PID family for the reposition only.
    Controller(double bottomIn, double limitIn, cascade_home::PidConfig transferPid)
        : bottomIn_(bottomIn), limitIn_(limitIn), pidConfig_(transferPid) {}

    void update(uint32_t now, bool enabled, bool request, bool motorsHealthy,
                const cascade_estimation::CascadeState& f) {
        if (!enabled) { cancel(); return; }
        if (request) {
            state_ = {};
            if (!healthy(now, motorsHealthy, f)) { finish(Phase::SensorFault); return; }
            state_.targetIn = f.heightIn + riseIn;
            if (std::fabs(f.heightIn - bottomIn_) > 0.35 || state_.targetIn + 0.65 > limitIn_) {
                finish(Phase::Limit); return;
            }
            started_ = now;
            enter(Phase::LowRest, now, f);
        }
        if (!state_.active()) return;
        if (!healthy(now, motorsHealthy, f)) { finish(Phase::SensorFault); return; }
        if (uint32_t(now - started_) >= timeoutMs) { finish(Phase::TimedOut); return; }
        if (f.heightIn >= limitIn_) { finish(Phase::Limit); return; }
        switch (state_.phase) {
            case Phase::LowRest:
            case Phase::HighRest:
                if (std::fabs(f.externalDegrees - baselineDegrees_) > shaftThresholdDeg ||
                    std::fabs(f.heightIn - baselineHeight_) > heightThresholdIn / 2) {
                    stableSince_ = now;
                    baselineDegrees_ = f.externalDegrees;
                    baselineHeight_ = f.heightIn;
                }
                if (uint32_t(now - stageAt_) > 1200) { finish(Phase::Unstable); break; }
                if (uint32_t(now - stableSince_) >= restMs) {
                    const bool rising = state_.phase == Phase::LowRest;
                    if (std::fabs(f.heightIn - (rising ? state_.targetIn - riseIn : state_.targetIn)) > 0.65) {
                        finish(Phase::Unstable); break;
                    }
                    enter(rising ? Phase::RampUp : Phase::RampDown, now, f);
                    state_.commandMv = rising ? stepMv : -stepMv;
                }
                break;
            case Phase::RampUp: ramp(now, 1, f); break;
            case Phase::RampDown: ramp(now, -1, f); break;
            case Phase::UpHold:
                if (uint32_t(now - stageAt_) >= restMs) {
                    auto config = pidConfig_;
                    config.targetHeightIn = state_.targetIn;
                    config.descentOnly = false;
                    config.maxVoltageMv = ceilingMv;
                    // Only the positioning move uses a floor, based on the measured upward result.
                    // The ramps themselves always start at 0.25 V.
                    config.minVoltageMv = std::min(ceilingMv, state_.upMv + stepMv);
                    config.quickMinVoltageMv = -1;
                    config.coarseVoltageMv = 0;
                    config.quickDistanceIn = 0;
                    transfer_ = cascade_home::PidController(config);
                    enter(Phase::Transfer, now, f);
                    updateTransfer(now, true, f);
                }
                break;
            case Phase::Transfer: updateTransfer(now, false, f); break;
            default: break;
        }
    }

    void cancel() { if (state_.active()) finish(Phase::Cancelled); }
    State state() const { return state_; }

  private:
    static bool healthy(uint32_t now, bool allConnected, const cascade_estimation::CascadeState& f) {
        return allConnected && f.referenceValid && f.heightValid && f.externalConnected &&
               std::isfinite(f.heightIn) && std::isfinite(f.externalDegrees) &&
               uint32_t(now - f.timestampMs) <= 50;
    }
    void enter(Phase phase, uint32_t now, const cascade_estimation::CascadeState& f) {
        state_.phase = phase;
        state_.commandMv = 0;
        stageAt_ = stableSince_ = stepAt_ = now;
        baselineHeight_ = f.heightIn;
        baselineDegrees_ = f.externalDegrees;
        shaftAt_ = heightAt_ = now;
        shaftCandidate_ = heightCandidate_ = false;
    }
    void finish(Phase phase) {
        state_.phase = phase;
        state_.commandMv = 0;
        transfer_.cancel();
    }
    void updateTransfer(uint32_t now, bool request, const cascade_estimation::CascadeState& f) {
        transfer_.update(now, true, false, request, f);
        const auto move = transfer_.state();
        if (move.active()) state_.commandMv = std::max(0, move.commandMv); // Never drive down here.
        else if (move.phase == cascade_home::Phase::Completed || move.phase == cascade_home::Phase::Overshot)
            enter(Phase::HighRest, now, f);
        else finish(Phase::TransferFault);
    }
    void ramp(uint32_t now, int sign, const cascade_estimation::CascadeState& f) {
        const double dh = sign * (f.heightIn - baselineHeight_);
        const double dp = sign * (f.externalDegrees - baselineDegrees_);
        if (dh > maxRampTravelIn || dp < -shaftThresholdDeg) { finish(Phase::Limit); return; }

        auto& shaftMv = sign > 0 ? state_.upShaftMv : state_.downShaftMv;
        if (shaftMv == 0 && dp >= shaftThresholdDeg) {
            if (!shaftCandidate_) { shaftCandidate_ = true; shaftAt_ = now; }
            if (uint32_t(now - shaftAt_) >= confirmMs) shaftMv = state_.commandMv;
        } else shaftCandidate_ = false;
        if (dh >= heightThresholdIn && dp >= shaftThresholdDeg) {
            if (!heightCandidate_) { heightCandidate_ = true; heightAt_ = now; }
            if (uint32_t(now - heightAt_) >= confirmMs) {
                (sign > 0 ? state_.upMv : state_.downMv) = state_.commandMv;
                if (sign > 0) enter(Phase::UpHold, now, f);
                else finish(Phase::Complete);
            }
            return; // Freeze the voltage during confirmation; don't overstate the threshold.
        }
        heightCandidate_ = false;
        if (shaftCandidate_) return; // Also keep shaft-only onset on one plateau.
        if (uint32_t(now - stepAt_) < stepMs) return;
        const int magnitude = std::abs(state_.commandMv);
        if (magnitude >= ceilingMv) { finish(Phase::NoBreakaway); return; }
        state_.commandMv = sign * std::min(ceilingMv, magnitude + stepMv);
        stepAt_ = now;
    }
    double bottomIn_, limitIn_;
    cascade_home::PidConfig pidConfig_;
    cascade_home::PidController transfer_;
    State state_;
    uint32_t started_ = 0, stageAt_ = 0, stableSince_ = 0, stepAt_ = 0, shaftAt_ = 0, heightAt_ = 0;
    double baselineHeight_ = 0, baselineDegrees_ = 0;
    bool shaftCandidate_ = false, heightCandidate_ = false;
};
} // namespace cascade_breakaway
