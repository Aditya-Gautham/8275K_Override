#include "subsystems/ratchet_claw.hpp"
#include "pros/error.h"
#include "pros/rtos.h"
#include "robot/mode.hpp"

namespace robot::subsystems {
namespace {
bool autonEnabled() { return robot::autonomousEnabled() && !robot::driverEnabled(); }
}

void RatchetClaw::initialize() {
    if (motor_) return;
    if (config_.port < 1 || config_.port > 21 ||
        config_.intakeVoltageMv <= 0 || config_.intakeVoltageMv > 12000) return;
    motor_.emplace(config_.reversed ? -config_.port : config_.port, pros::MotorGears::green);
    motor_->set_brake_mode(pros::MotorBrake::hold);
    needsBrake_ = true;
    brake(); // Before the output task starts.
}

uint32_t RatchetClaw::nextRequest(uint32_t previous, Request kind, uint32_t flags) {
    return ((previous & ~flagsMask) + flagsMask + 1u) | uint32_t(kind) | flags;
}

void RatchetClaw::resetIntake(uint32_t now) {
    intakeLimit_.store(IntakeLimit::None);
    intakeCurrentMa_.store(-1);
    intakeStarted_ = lastCurrentSample_ = now;
    currentWallSince_.reset();
}

void RatchetClaw::brake() {
    mode_.store(Mode::Stopped);
    if (needsBrake_) needsBrake_ = motor_->brake() != PROS_SUCCESS;
}

void RatchetClaw::stop() {
    auto previous = requested_.load();
    for (;;) {
        const bool keepDriver = (previous & kindMask) == uint32_t(Request::Driver) && robot::driverEnabled();
        const auto next = keepDriver ? nextRequest(previous, Request::Driver, 4u | 8u) :
                                      nextRequest(previous, Request::Stop);
        if (requested_.compare_exchange_weak(previous, next)) return;
    }
}

bool RatchetClaw::publishAutonomous(Request kind, uint32_t flags) {
    auto previous = requested_.load();
    if (!autonEnabled() || !connected()) return false;
    if (kind == Request::Outtake && (config_.openVoltageMv <= 0 || config_.openVoltageMv > 12000)) return false;
    // A normal intake call restarts capture detection even if already intaking.
    const bool rearmIntake = kind == Request::Intake && !(flags & overrideFlag);
    if (!rearmIntake && (previous & flagsMask) == (uint32_t(kind) | flags))
        return requested_.load() == previous && autonEnabled();
    return requested_.compare_exchange_strong(previous, nextRequest(previous, kind, flags));
}

bool RatchetClaw::intake() { return publishAutonomous(Request::Intake); }
bool RatchetClaw::intakeOverride() { return publishAutonomous(Request::Intake, overrideFlag); }
bool RatchetClaw::outtake() { return publishAutonomous(Request::Outtake); }

void RatchetClaw::beginDriverControl(bool intakeHeld, bool openHeld) {
    auto previous = requested_.load();
    if (!robot::driverEnabled()) return;
    const uint32_t initialButtons = (intakeHeld ? 4u : 0u) | (openHeld ? 8u : 0u);
    requested_.compare_exchange_strong(previous, nextRequest(previous, Request::Driver, initialButtons));
}

void RatchetClaw::updateDriverInput(bool enabled, bool intakeHeld, bool openHeld) {
    const auto request = requested_.load();
    if ((request & kindMask) != uint32_t(Request::Driver) || !robot::driverEnabled()) return;
    const uint32_t inputs = 8u | (enabled ? 1u : 0u) | (intakeHeld ? 2u : 0u) | (openHeld ? 4u : 0u);
    driverUpdated_.store(pros::c::millis());
    driverFrame_.store((request & ~flagsMask) | inputs);
}

bool RatchetClaw::consumeDriverCapture() {
    const auto job = driverCaptureJob_.exchange(0);
    return job != 0 && requested_.load() == job && robot::driverEnabled() &&
           intaking() && intakeLimit() == IntakeLimit::CurrentWall && connected();
}

bool RatchetClaw::consumeAutonomousCapture() {
    const auto job = autonomousCaptureJob_.exchange(0);
    return job != 0 && requested_.load() == job && autonEnabled() &&
           intaking() && intakeLimit() == IntakeLimit::CurrentWall && connected();
}

bool RatchetClaw::autonomousCaptureConfirmed() {
    const auto job = requested_.load();
    return (job & kindMask) == uint32_t(Request::Intake) && confirmedAutonomousIntakeJob_.load() == job &&
           autonEnabled() && intaking() && intakeLimit() == IntakeLimit::CurrentWall &&
           connected() && requested_.load() == job;
}

RatchetClaw::IntakeLimit RatchetClaw::checkIntakeCurrent(uint32_t now) {
    if (config_.intakeCurrentWallMa <= 0 || config_.intakeCurrentWallMa == PROS_ERR ||
        config_.intakeCurrentMaxGapMs == 0) return IntakeLimit::CurrentUnavailable;
    if (uint32_t(now - intakeStarted_) < config_.intakeSpinupMs) return IntakeLimit::None;

    const int current = motor_->get_current_draw();
    if (current == PROS_ERR || current < 0) {
        intakeCurrentMa_.store(-1);
        return IntakeLimit::CurrentUnavailable;
    }
    intakeCurrentMa_.store(current);
    // Keep one capture confirmation per intake attempt even if current falls.
    if (intakeLimit_.load() == IntakeLimit::CurrentWall) return IntakeLimit::CurrentWall;
    if (uint32_t(now - lastCurrentSample_) > config_.intakeCurrentMaxGapMs ||
        current < config_.intakeCurrentWallMa) currentWallSince_.reset();
    lastCurrentSample_ = now;
    if (current < config_.intakeCurrentWallMa) return IntakeLimit::None;
    if (!currentWallSince_) currentWallSince_ = now;
    return uint32_t(now - *currentWallSince_) >= config_.intakeWallConfirmMs ?
        IntakeLimit::CurrentWall : IntakeLimit::None;
}

void RatchetClaw::service() {
    if (!motor_) return;
    const auto job = requested_.load();
    const auto kind = static_cast<Request>(job & kindMask);
    const auto now = pros::c::millis();
    const bool changed = job != seenRequest_;
    if (changed) {
        seenRequest_ = job;
        if (kind == Request::Driver) buttons_.begin((job & 4u) != 0, (job & 8u) != 0);
        resetIntake(now);
    }

    const auto previous = changed ? Mode::Stopped : mode_.load();
    const bool driver = kind == Request::Driver;
    const auto cancelThisJob = [&] {
        // Never revoke a newer command if it arrived during this tick.
        auto expected = job;
        requested_.compare_exchange_strong(expected, nextRequest(job, Request::Stop));
    };
    Mode next = Mode::Stopped;
    if (driver && robot::driverEnabled()) {
        const auto frame = driverFrame_.load();
        if ((frame & ~flagsMask) == (job & ~flagsMask) && (frame & 8u)) {
            const bool fresh = uint32_t(pros::c::millis() - driverUpdated_.load()) <= 50;
            const bool enabled = fresh && (frame & 1u) && connected();
            next = buttons_.update(previous, enabled, (frame & 2u) != 0, (frame & 4u) != 0, now);
        }
    } else if ((kind == Request::Intake || kind == Request::Outtake) && autonEnabled() && connected()) {
        next = kind == Request::Intake ? Mode::Intaking : Mode::Opening;
    } else if (kind != Request::Stop) {
        cancelThisJob();
    }

    if (next != previous) resetIntake(now);
    int voltage = 0;
    bool capture = false;
    if (next == Mode::Opening && config_.openVoltageMv > 0 && config_.openVoltageMv <= 12000)
        voltage = -config_.openVoltageMv;
    else if (next == Mode::Intaking && kind == Request::Intake && (job & overrideFlag)) {
        // Current is diagnostic only for the explicit override; it can't trigger lift assist.
        const int current = motor_->get_current_draw();
        intakeCurrentMa_.store(current == PROS_ERR || current < 0 ? -1 : current);
        intakeLimit_.store(IntakeLimit::None);
        voltage = config_.intakeVoltageMv;
    } else if (next == Mode::Intaking) {
        const auto previousLimit = intakeLimit_.load();
        const auto limit = checkIntakeCurrent(now);
        intakeLimit_.store(limit);
        capture = previousLimit != IntakeLimit::CurrentWall && limit == IntakeLimit::CurrentWall;
        voltage = config_.intakeVoltageMv;
    }
    // Recheck ownership right before a nonzero write. No other task writes P3.
    if (!voltage || requested_.load() != job || (driver ? !robot::driverEnabled() : !autonEnabled())) {
        brake();
        return;
    }
    needsBrake_ = true; // If a powered write fails, attempt a zero immediately.
    if (motor_->move_voltage(voltage) != PROS_SUCCESS) {
        if (!driver) cancelThisJob();
        brake();
        return;
    }
    mode_.store(next);
    if (capture && driver) driverCaptureJob_.store(job);
    else if (capture) {
        confirmedAutonomousIntakeJob_.store(job);
        autonomousCaptureJob_.store(job);
    }
}

bool RatchetClaw::connected() {
    return motor_ && motor_->is_installed();
}
} // namespace robot::subsystems
