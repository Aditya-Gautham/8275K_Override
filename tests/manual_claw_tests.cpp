#include <cassert>
#include <cstdio>
#include "subsystems/claw.hpp"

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
    defaultClaw.updateDriverInput(true, true);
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
    for (int i = 0; i < 100; ++i) claw.updateDriverInput(true, true);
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
    claw.updateDriverInput(false, true); // B edge consumed while Y owns claw opening
    claw.open(); // Y opens before lift travel
    claw.updateDriverInput(false, false);
    claw.updateDriverInput(false, true);
    expect(claw, ClawPosition::Open, false);
    claw.updateDriverInput(true, true); // held B cannot close on Y completion
    expect(claw, ClawPosition::Open, false);
    claw.updateDriverInput(true, false);
    claw.updateDriverInput(true, true); // fresh post-macro press resumes toggling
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
    std::puts("Manual claw valve, toggle edges, mode retention and polarity: PASS");
}
