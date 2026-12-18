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
    buttons_.begin(intakeHeld, openHeld);
}

void RatchetClaw::updateDriverInput(bool enabled, bool intakeHeld, bool openHeld) {
    const bool ready = enabled && robot::driverEnabled() && connected();
    const auto previous = mode_.load();
    const auto next = buttons_.update(previous, ready, intakeHeld, openHeld);
    if (next == Mode::Stopped ||
        (next == Mode::Opening && (config_.openVoltageMv <= 0 || config_.openVoltageMv > 12000))) {
        stop();
        return;
    }
    if (next != previous) mode_.store(next);

    if (!robot::driverEnabled()) { stop(); return; }
    const auto mode = mode_.load();
    if (mode == Mode::Opening) motor_->move_voltage(-config_.openVoltageMv);
    else if (mode == Mode::Intaking) motor_->move_voltage(config_.intakeVoltageMv);
    else stop();
}

bool RatchetClaw::connected() {
    return motor_ && motor_->is_installed();
}
} // namespace robot::subsystems
