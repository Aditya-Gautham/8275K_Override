#include "subsystems/claw.hpp"
#include "pros/rtos.h"

namespace robot::subsystems {
Claw::Claw(ClawConfig config) : config_(config), valve_(config.port, config.closedValue) {}

void Claw::initialize() {
    if (initialized_) return;
    initialized_ = true;
    bWasHeld_ = false;
    close();
}
void Claw::command(ClawPosition position) {
    const auto owner = driverTask_.load();
    if (owner && owner != pros::c::task_get_current()) return;
    valve_.set_value(position == ClawPosition::Closed ? config_.closedValue : !config_.closedValue);
    position_.store(position);
}
void Claw::open() { command(ClawPosition::Open); }
void Claw::close() { command(ClawPosition::Closed); }
void Claw::toggle() { command(position() == ClawPosition::Open ? ClawPosition::Closed : ClawPosition::Open); }
ClawPosition Claw::position() const { return position_.load(); }

void Claw::beginDriverControl(bool bHeld) {
    driverTask_.store(pros::c::task_get_current());
    bWasHeld_ = bHeld;
}
void Claw::beginAutonomousControl() { driverTask_.store(nullptr); }
bool Claw::updateDriverInput(bool enabled, bool bHeld) {
    const auto owner = driverTask_.load();
    if (owner && owner != pros::c::task_get_current()) return false;
    const bool pressed = bHeld && !bWasHeld_;
    bWasHeld_ = bHeld; // disabled observations cannot queue a toggle
    if (!enabled || !pressed) return false;
    toggle();
    return true;
}
} // namespace robot::subsystems
