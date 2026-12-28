#include "subsystems/claw.hpp"
#include <cstdlib>
#include "pros/error.h"
#include "pros/rtos.h"
#include "robot/mode.hpp"

namespace robot::subsystems {
namespace {
bool autonEnabled() { return robot::autonomousEnabled() && !robot::driverEnabled(); }
}

void Claw::initialize() {
    if (motor_) return;
    if (config_.port < 1 || config_.port > 21 ||
        config_.rotationPort < 1 || config_.rotationPort > 21 || config_.rotationPort == config_.port ||
        config_.openAngleCdeg >= 0 || config_.openAngleCdeg <= -18000 ||
        config_.matchloadAngleCdeg <= config_.openAngleCdeg || config_.matchloadAngleCdeg >= 18000 ||
        config_.matchloadToleranceCdeg <= 0 ||
        config_.matchloadToleranceCdeg >= 18000 - config_.matchloadAngleCdeg ||
        config_.matchloadToleranceCdeg >= config_.matchloadAngleCdeg - config_.openAngleCdeg ||
        config_.openToleranceCdeg <= 0 || config_.openToleranceCdeg >= -config_.openAngleCdeg ||
        config_.closeVoltageMv <= 0 || config_.closeVoltageMv > 12000 ||
        config_.closeCurrentLimitMa <= 0 || config_.closeCurrentLimitMa == PROS_ERR ||
        config_.limitedCloseVoltageMv <= 0 || config_.limitedCloseVoltageMv > config_.closeVoltageMv ||
        config_.maxTravelMv <= 0 || config_.maxTravelMv > 12000 ||
        config_.pid.maxIntegralMv > config_.maxTravelMv || !config_.pid.valid()) return;
    motor_.emplace(config_.reversed ? -config_.port : config_.port, pros::MotorGears::green);
    rotation_.emplace(config_.rotationPort); // Keep the sensor's stored zero; never tare here.
    brake(); // Before the output task starts.
}

uint32_t Claw::nextRequest(uint32_t previous, Request kind, uint32_t flags) {
    return ((previous & ~flagsMask) + flagsMask + 1u) | uint32_t(kind) | flags;
}

bool Claw::ensureHoldMode() {
    if (!holdConfigured_) {
        holdConfigured_ = motor_->set_brake_mode(pros::MotorBrake::hold) == PROS_SUCCESS;
        needsBrake_ = true;
    }
    return holdConfigured_;
}

bool Claw::brake() {
    const bool holding = ensureHoldMode();
    if (needsBrake_) needsBrake_ = motor_->brake() != PROS_SUCCESS;
    return holding && !needsBrake_;
}

void Claw::stop() {
    auto previous = requested_.load();
    for (;;) {
        const bool keepDriver = (previous & kindMask) == uint32_t(Request::Driver) && robot::driverEnabled();
        const auto next = keepDriver ? nextRequest(previous, Request::Driver, initialR1Held | initialR2Held) :
                                      nextRequest(previous, Request::Stop);
        if (requested_.compare_exchange_weak(previous, next)) return;
    }
}

bool Claw::publishAutonomous(Request kind, uint32_t flags) {
    return publishAutonomousIfCurrent(requested_.load(), kind, flags);
}

bool Claw::publishAutonomousIfCurrent(uint32_t previous, Request kind, uint32_t flags) {
    if (!autonEnabled() || !motor_ || !motor_->is_installed() ||
        (kind != Request::Close && !rotation_->is_installed())) return false;
    return requested_.compare_exchange_strong(previous, nextRequest(previous, kind, flags));
}

bool Claw::open() { return publishAutonomous(Request::Open); }
bool Claw::close(ClawCloseOptions options) {
    const uint32_t flags = (options.liftAssist ? 0u : skipLiftAssist) |
                           (options.fullVoltage ? fullCloseVoltage : 0u);
    return publishAutonomous(Request::Close, flags);
}
bool Claw::matchload() { return publishAutonomous(Request::Matchload); }

uint32_t Claw::closeTripToken() const {
    const auto trip = activeTrip_.load();
    return trip != 0 && closing() && trippedRequest_.load() == requested_.load() &&
           activeTrip_.load() == trip ? trip : 0;
}

void Claw::beginDriverControl(bool closeHeld, bool openHeld) {
    auto previous = requested_.load();
    if (!robot::driverEnabled()) return;
    const uint32_t initialButtons = (closeHeld ? initialR1Held : 0u) | (openHeld ? initialR2Held : 0u);
    requested_.compare_exchange_strong(previous, nextRequest(previous, Request::Driver, initialButtons));
}

void Claw::updateDriverInput(bool enabled, bool closeHeld, bool openHeld) {
    const auto request = requested_.load();
    if ((request & kindMask) != uint32_t(Request::Driver) || !robot::driverEnabled()) return;
    const uint32_t inputs = 8u | (enabled ? 1u : 0u) | (closeHeld ? 2u : 0u) | (openHeld ? 4u : 0u);
    driverUpdated_.store(pros::c::millis());
    driverFrame_.store((request & ~flagsMask) | inputs);
}

void Claw::service(bool driverHomeContact) {
    if (!motor_) return;
    const auto job = requested_.load();
    const auto kind = static_cast<Request>(job & kindMask);
    const auto now = pros::c::millis();
    bool newAttempt = job != seenRequest_;
    if (newAttempt) {
        seenRequest_ = job;
        driverGoal_ = Request::Stop;
        r1WasHeld_ = (job & initialR1Held) != 0;
        r2WasHeld_ = (job & initialR2Held) != 0;
    }

    const int rawAngle = rotation_->is_installed() ? rotation_->get_angle() : invalidAngleCdeg;
    const bool validAngle = rawAngle >= 0 && rawAngle < invalidAngleCdeg;
    const bool motorOnline = motor_->is_installed();
    if (!motorOnline) { holdConfigured_ = false; needsBrake_ = true; } // Reassert HOLD after reconnection.
    angleCdeg_.store(validAngle ? rawAngle : invalidAngleCdeg);
    // Work on the signed arc through zero: 290 degrees is -70, never +290.
    const int angle = validAngle ? (rawAngle >= 18000 ? rawAngle - invalidAngleCdeg : rawAngle) : 0;
    const bool driver = kind == Request::Driver;
    Request goal = Request::Stop;
    if (driver && robot::driverEnabled()) {
        const auto frame = driverFrame_.load();
        const bool ownsFrame = (frame & ~flagsMask) == (job & ~flagsMask) && (frame & 8u);
        const bool fresh = uint32_t(pros::c::millis() - driverUpdated_.load()) <= 50;
        if (ownsFrame && fresh && (frame & 1u)) {
            const bool r1 = (frame & 2u) != 0, r2 = (frame & 4u) != 0;
            if (r2 && !r2WasHeld_) { driverGoal_ = Request::Open; newAttempt = true; }
            else if (r1 && !r1WasHeld_) {
                driverGoal_ = driverGoal_ == Request::Close ? Request::Matchload : Request::Close;
                newAttempt = true;
            } else if (driverHomeContact) {
                const bool inBand = validAngle &&
                    std::abs(angle - config_.matchloadAngleCdeg) <= config_.matchloadToleranceCdeg;
                // B always selects matchload, but must not restart an active
                // matchload move or release HOLD when already in its band.
                newAttempt |= driverGoal_ != Request::Matchload || aborted_ || (targetFinished_ && !inBand);
                driverGoal_ = Request::Matchload;
            }
            r1WasHeld_ = r1;
            r2WasHeld_ = r2;
        } else if (ownsFrame) {
            // A lost link or stale input must not resume a previous move on reconnect.
            driverGoal_ = Request::Stop;
            r1WasHeld_ = r2WasHeld_ = true;
        }
        goal = driverGoal_;
    } else if ((kind == Request::Close || kind == Request::Open || kind == Request::Matchload) && autonEnabled()) {
        goal = kind;
    } else if (kind != Request::Stop) {
        auto expected = job;
        requested_.compare_exchange_strong(expected, nextRequest(job, Request::Stop));
    }

    if (newAttempt || goal == Request::Stop) {
        targetFinished_ = aborted_ = false;
        activeTrip_.store(0);
    }
    if (goal == Request::Stop) {
        positionState_.store(validAngle ? PositionState::Idle : PositionState::SensorFault);
        if (motorOnline) brake();
        return;
    }
    if (aborted_) { if (motorOnline) brake(); return; }
    const auto abort = [&](PositionState fault) {
        aborted_ = true;
        activeTrip_.store(0);
        positionState_.store(fault);
        if (motorOnline) brake();
    };
    const bool closing = goal == Request::Close;
    const bool centering = goal == Request::Matchload;
    if (!motorOnline) { abort(PositionState::MotorFault); return; }
    if (!closing && !validAngle) { abort(PositionState::SensorFault); return; }
    // Recheck ownership before changing the motor command.
    if (requested_.load() != job || (driver ? !robot::driverEnabled() : !autonEnabled())) {
        brake();
        return;
    }
    if (!ensureHoldMode()) { abort(PositionState::MotorFault); return; }
    const auto applyVoltage = [&](int mv, PositionState state) {
        needsBrake_ = true;
        if (motor_->move_voltage(mv) != PROS_SUCCESS) { abort(PositionState::MotorFault); return false; }
        positionState_.store(state);
        return true;
    };
    if (closing) {
        // Driver and opted-in auton closes keep full grip voltage but still report current trips.
        const bool fullVoltage = driver || (job & fullCloseVoltage);
        const int currentMa = motor_->get_current_draw();
        const bool validCurrent = currentMa != PROS_ERR && currentMa >= 0;
        const bool tripped = validCurrent && currentMa >= config_.closeCurrentLimitMa;
        const bool fullGrip = fullVoltage || (validCurrent && !tripped);
        const bool applied = applyVoltage(fullGrip ? config_.closeVoltageMv : config_.limitedCloseVoltageMv,
                                          PositionState::Closing);
        if (applied && tripped && (driver || !(job & skipLiftAssist)) &&
            !activeTrip_.load() && requested_.load() == job) {
            if (++tripSequence_ == 0) ++tripSequence_;
            trippedRequest_.store(job);
            activeTrip_.store(tripSequence_);
        }
        return;
    }
    if (newAttempt) {
        const int target = centering ? config_.matchloadAngleCdeg : config_.openAngleCdeg;
        pid_.start(now, angle, {.targetCdeg = target,
                               .toleranceCdeg = centering ? config_.matchloadToleranceCdeg : config_.openToleranceCdeg,
                               .maxMv = config_.maxTravelMv});
    }
    using Phase = claw_pid::Phase;
    const auto output = targetFinished_ ? claw_pid::Output{Phase::Settled} : pid_.update(now, angle);
    if (output.phase == Phase::TimedOut) { abort(PositionState::Timeout); return; }
    if (output.phase == Phase::Settled) {
        targetFinished_ = true;
        const auto state = centering ? PositionState::CenterHold : PositionState::OpenHold;
        positionState_.store(brake() ? state : PositionState::MotorFault);
        return;
    }
    applyVoltage(output.voltageMv, centering ?
                 (output.phase == Phase::Settling ? PositionState::CenterSettling : PositionState::Centering) :
                 PositionState::Opening);
}

bool Claw::connected() {
    return motor_ && motor_->is_installed() && rotation_ && rotation_->is_installed();
}
} // namespace robot::subsystems
