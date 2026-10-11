#include "subsystems/claw.hpp"

namespace robot::subsystems {
Claw::Claw(ClawConfig config) : config_(config), valve_(config.port, !config.closedValue) {}

void Claw::initialize() {
    if (initialized_) return;
    initialized_ = true;
    bWasHeld_ = false;
    open();
}
void Claw::command(ClawPosition position) {
    valve_.set_value(position == ClawPosition::Closed ? config_.closedValue : !config_.closedValue);
    position_.store(position);
}
void Claw::open() { command(ClawPosition::Open); }
void Claw::close() { command(ClawPosition::Closed); }
void Claw::toggle() { command(position() == ClawPosition::Open ? ClawPosition::Closed : ClawPosition::Open); }
ClawPosition Claw::position() const { return position_.load(); }

void Claw::beginDriverControl(bool bHeld) { bWasHeld_ = bHeld; }
void Claw::updateDriverInput(bool enabled, bool bHeld) {
    const bool pressed = bHeld && !bWasHeld_;
    bWasHeld_ = bHeld; // disabled observations cannot queue a toggle
    if (enabled && pressed) toggle();
}
} // namespace robot::subsystems
