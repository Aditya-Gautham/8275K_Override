#include "subsystems/toggle_pistons.hpp"

namespace robot::subsystems {
TogglePistons::TogglePistons(TogglePistonsConfig config) : config_(config), valve_(config.port, config.upValue) {}

void TogglePistons::initialize() {
    if (initialized_) return;
    initialized_ = true;
    r2WasHeld_ = false;
    raise();
}
void TogglePistons::command(TogglePosition position) {
    valve_.set_value(position == TogglePosition::Up ? config_.upValue : !config_.upValue);
    position_.store(position);
}
void TogglePistons::raise() { command(TogglePosition::Up); }
void TogglePistons::deploy() { command(TogglePosition::Down); }
void TogglePistons::toggle() { command(position() == TogglePosition::Up ? TogglePosition::Down : TogglePosition::Up); }
TogglePosition TogglePistons::position() const { return position_.load(); }

void TogglePistons::beginDriverControl(bool r2Held) { r2WasHeld_ = r2Held; }
void TogglePistons::updateDriverInput(bool enabled, bool r2Held) {
    const bool pressed = r2Held && !r2WasHeld_;
    r2WasHeld_ = r2Held; // Disabled observations cannot queue a toggle.
    if (enabled && pressed) toggle();
}
} // namespace robot::subsystems
