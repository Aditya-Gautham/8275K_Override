#include "subsystems/ratchet_claw.hpp"
#include "robot/mode.hpp"

namespace robot::subsystems {
void RatchetClaw::initialize() {
    if (motor_) return;
    if (config_.port < 1 || config_.port > 21 ||
        config_.intakeVoltageMv <= 0 || config_.intakeVoltageMv > 12000) return;
    motor_.emplace(config_.reversed ? -config_.port : config_.port, pros::MotorGears::green);
    motor_->set_brake_mode(pros::MotorBrake::hold);
    stop();
}

void RatchetClaw::stop() {
    mode_.store(Mode::Stopped);
    if (motor_) motor_->brake(); // Use the configured Hold mode while enabled.
}

void RatchetClaw::beginDriverControl(bool intakeHeld, bool openHeld) {
    stop();
    intakeWasHeld_ = intakeHeld; // A button held during mode entry is not a new press.
    openNeedsRelease_ = openHeld;
}

void RatchetClaw::updateDriverInput(bool enabled, bool intakeHeld, bool openHeld) {
    const bool intakePressed = intakeHeld && !intakeWasHeld_;
    intakeWasHeld_ = intakeHeld;
    if (!enabled || !robot::driverEnabled() || !connected()) {
        stop();
        intakeWasHeld_ = openNeedsRelease_ = true; // Require release after a lost link/device.
        return;
    }
    if (!openHeld) openNeedsRelease_ = false;
    const auto previous = mode_.load();
    if (openHeld && !openNeedsRelease_) {
        if (config_.openVelocityRpm <= 0 || config_.openVelocityRpm > drive_bringup::pending::clawMotorRpm) {
            stop();
            return;
        }
        mode_.store(Mode::Opening); // R2 takes priority and clears the intake latch.
    } else if (previous == Mode::Opening) {
        stop(); // Releasing R2 holds immediately; don't resume intake.
        return;
    } else if (intakePressed) {
        mode_.store(previous == Mode::Intaking ? Mode::Stopped : Mode::Intaking);
    }

    if (!robot::driverEnabled()) { stop(); return; }
    const auto mode = mode_.load();
    if (mode == Mode::Opening) motor_->move_velocity(-config_.openVelocityRpm);
    else if (mode == Mode::Intaking) motor_->move_voltage(config_.intakeVoltageMv);
    else stop();
}

bool RatchetClaw::connected() {
    return motor_ && motor_->is_installed();
}
} // namespace robot::subsystems
