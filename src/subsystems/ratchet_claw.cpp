#include "subsystems/ratchet_claw.hpp"
#include <algorithm>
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
    currentFreeSince_.reset();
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
    // Same command again is a no-op; intake() and intakeOverride() differ by the flag.
    if ((previous & flagsMask) == (uint32_t(kind) | flags)) return requested_.load() == previous && autonEnabled();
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
    if (intakeLimit_.load() == IntakeLimit::CurrentWall) {
        // Holding at the retention voltage. A stalled motor draws far less here
        // than at 12 V, so the 12 V wall threshold cannot be reused: release
        // only on a sustained draw below the separate, lower release threshold.
        if (config_.retentionReleaseMa <= 0) return IntakeLimit::CurrentWall; // latched
        const bool gap = uint32_t(now - lastCurrentSample_) > config_.intakeCurrentMaxGapMs;
        lastCurrentSample_ = now;
        if (gap || current >= config_.retentionReleaseMa) currentFreeSince_.reset();
        if (current >= config_.retentionReleaseMa) return IntakeLimit::CurrentWall;
        if (!currentFreeSince_) currentFreeSince_ = now;
        if (uint32_t(now - *currentFreeSince_) < config_.retentionReleaseConfirmMs) return IntakeLimit::CurrentWall;
        resetIntake(now); // Back to full voltage; the spin-up window hides the inrush.
        return IntakeLimit::None;
    }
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
            next = buttons_.update(previous, enabled, (frame & 2u) != 0, (frame & 4u) != 0);
        }
    } else if ((kind == Request::Intake || kind == Request::Outtake) && autonEnabled() && connected()) {
        next = kind == Request::Intake ? Mode::Intaking : Mode::Opening;
    } else if (kind != Request::Stop) {
        cancelThisJob();
    }

    if (next != previous) resetIntake(now);
    int voltage = 0;
    if (next == Mode::Opening && config_.openVoltageMv > 0 && config_.openVoltageMv <= 12000)
        voltage = -config_.openVoltageMv;
    else if (next == Mode::Intaking && kind == Request::Intake && (job & overrideFlag)) {
        // intakeOverride(): full voltage with no current trip. The current is
        // still read, but only for the LIFT tab; a bad reading changes nothing.
        const int current = motor_->get_current_draw();
        intakeCurrentMa_.store(current == PROS_ERR || current < 0 ? -1 : current);
        intakeLimit_.store(IntakeLimit::None);
        voltage = config_.intakeVoltageMv;
    } else if (next == Mode::Intaking) {
        const auto limit = checkIntakeCurrent(now);
        intakeLimit_.store(limit);
        if (limit == IntakeLimit::CurrentUnavailable) {
            if (!driver) cancelThisJob();
            motor_->set_brake_mode(pros::MotorBrake::hold);
        } else {
            const int retained = std::clamp(config_.retentionVoltageMv, 0, config_.intakeVoltageMv);
            voltage = limit == IntakeLimit::CurrentWall ? retained : config_.intakeVoltageMv;
        }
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
}

bool RatchetClaw::connected() {
    return motor_ && motor_->is_installed();
}
} // namespace robot::subsystems
