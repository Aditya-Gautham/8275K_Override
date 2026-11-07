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

void Claw::openIn(std::uint32_t delayMs) {
    scheduled_.store(0); scheduledDueMs_.store(0); scheduledDelayMs_.store(delayMs); scheduled_.store(1);
}
void Claw::closeIn(std::uint32_t delayMs) {
    scheduled_.store(0); scheduledDueMs_.store(0); scheduledDelayMs_.store(delayMs); scheduled_.store(2);
}
void Claw::cancelScheduled() { scheduled_.store(0); scheduledDueMs_.store(0); }
bool Claw::scheduledPending() const { return scheduled_.load() != 0; }
bool Claw::service(std::uint32_t nowMs) {
    const int what = scheduled_.load();
    if (what == 0) return false;
    std::uint32_t due = scheduledDueMs_.load();
    if (due == 0) { // first service after the call: the clock starts here (<= 5 ms late)
        due = nowMs + scheduledDelayMs_.load();
        if (due == 0) due = 1;
        scheduledDueMs_.store(due);
    }
    if (std::int32_t(nowMs - due) < 0) return false;
    scheduled_.store(0); scheduledDueMs_.store(0);
    command(what == 1 ? ClawPosition::Open : ClawPosition::Closed);
    return true;
}

void Claw::beginDriverControl(bool bHeld) {
    cancelScheduled(); // a route's pending open/close never fires into driver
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
