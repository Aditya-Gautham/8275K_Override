#include <cassert>
#include <cstdio>
#include "subsystems/claw.hpp"
#include "pros/rtos.h"

using robot::subsystems::Claw;
using robot::subsystems::ClawPosition;

void expect(const Claw& claw, ClawPosition position, bool value) {
    assert(claw.position() == position);
    assert(pros::adi::valveWrites.back().port == 'H');
    assert(pros::adi::valveWrites.back().value == value);
}

int main() {
    // Actual default matches the operator's observed valve direction.
    assert(robot::subsystems::ClawConfig{}.closedValue == false);
    Claw defaultClaw;
    expect(defaultClaw, ClawPosition::Closed, false);
    defaultClaw.initialize();
    expect(defaultClaw, ClawPosition::Closed, false);
    defaultClaw.beginDriverControl(false);
    assert(defaultClaw.updateDriverInput(true, true));
    expect(defaultClaw, ClawPosition::Open, true);
    defaultClaw.close();
    expect(defaultClaw, ClawPosition::Closed, false);

    // Keep exercising configurable opposite polarity and all button/mode cases.
    Claw claw({'H', true});
    expect(claw, ClawPosition::Closed, true); // no startup-open pulse, even before initialize
    claw.initialize();
    expect(claw, ClawPosition::Closed, true);
    claw.beginDriverControl(false);
    claw.updateDriverInput(true, true);
    expect(claw, ClawPosition::Open, false); // first B releases the default-closed claw
    auto writes = pros::adi::valveWrites.size();
    for (int i = 0; i < 100; ++i) assert(!claw.updateDriverInput(true, true));
    assert(pros::adi::valveWrites.size() == writes); // held B never repeats
    claw.updateDriverInput(true, false);
    claw.updateDriverInput(true, true);
    expect(claw, ClawPosition::Closed, true);
    claw.updateDriverInput(true, false);
    claw.updateDriverInput(true, true);
    expect(claw, ClawPosition::Open, false);
    claw.close(); // preload state for mode-retention checks below

    // Disabled/autonomous inputs do not actuate, reopen or queue a toggle.
    writes = pros::adi::valveWrites.size();
    claw.updateDriverInput(false, false);
    claw.updateDriverInput(false, true);
    claw.updateDriverInput(false, false);
    assert(pros::adi::valveWrites.size() == writes);
    expect(claw, ClawPosition::Closed, true);
    claw.initialize(); // mode transitions/repeated initialize must not reopen
    assert(pros::adi::valveWrites.size() == writes);
    claw.beginDriverControl(true);
    claw.updateDriverInput(true, true);
    assert(pros::adi::valveWrites.size() == writes); // held on re-entry ignored
    claw.updateDriverInput(true, false);
    claw.updateDriverInput(true, true);
    expect(claw, ClawPosition::Open, false);

    claw.close();
    expect(claw, ClawPosition::Closed, true);
    claw.open();
    expect(claw, ClawPosition::Open, false);
    claw.toggle();
    expect(claw, ClawPosition::Closed, true);
    claw.beginDriverControl(false);
    assert(claw.updateDriverInput(true, true));
    expect(claw, ClawPosition::Open, false);
    assert(!claw.updateDriverInput(true, false));
    assert(claw.updateDriverInput(true, true)); // Next sampled press: no timed cooldown.
    expect(claw, ClawPosition::Closed, true);
    Claw restarted({'H', true});
    restarted.initialize();
    expect(restarted, ClawPosition::Closed, true); // new program instance starts closed

    Claw inverted({'H', false});
    inverted.initialize();
    expect(inverted, ClawPosition::Closed, false);
    inverted.close();
    expect(inverted, ClawPosition::Closed, false);
    inverted.toggle();
    expect(inverted, ClawPosition::Open, true);

    // A cancelled autonomous task cannot undo B after driver takes H ownership,
    // even when the drivetrain worker failed to acknowledge its handoff.
    int driverTask, oldAutonTask, nextDriverTask;
    pros::c::currentTask = &driverTask;
    Claw owned;
    owned.initialize();
    owned.beginDriverControl(false);
    assert(owned.updateDriverInput(true, true));
    expect(owned, ClawPosition::Open, true);
    writes = pros::adi::valveWrites.size();
    pros::c::currentTask = &oldAutonTask;
    owned.open(); owned.close(); owned.toggle();
    assert(!owned.updateDriverInput(true, false));
    assert(pros::adi::valveWrites.size() == writes);
    pros::c::currentTask = &driverTask;
    assert(!owned.updateDriverInput(true, true)); // stale task did not consume B's edge state
    owned.updateDriverInput(true, false);
    assert(owned.updateDriverInput(true, true));
    expect(owned, ClawPosition::Closed, false);
    owned.beginAutonomousControl(); // retains position; next route may command H
    assert(pros::adi::valveWrites.size() == writes + 1);
    pros::c::currentTask = &oldAutonTask;
    owned.open();
    expect(owned, ClawPosition::Open, true);
    pros::c::currentTask = &nextDriverTask;
    owned.beginDriverControl(false);
    assert(owned.updateDriverInput(true, true));
    expect(owned, ClawPosition::Closed, false);
    writes = pros::adi::valveWrites.size();
    pros::c::currentTask = &driverTask;
    owned.open();
    assert(pros::adi::valveWrites.size() == writes);
    std::puts("Manual claw valve, toggle edges, mode retention and polarity: PASS");
}
