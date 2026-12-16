#include <cassert>
#include <cstdio>
#include <functional>
#include "subsystems/claw.hpp"
#include "pros/rtos.h"

namespace fixture {
inline bool autonomous = false;
inline std::function<void()> beforeModeRead;
}
namespace robot {
bool autonomousEnabled() {
    if (fixture::beforeModeRead) {
        auto callback = std::move(fixture::beforeModeRead);
        fixture::beforeModeRead = {};
        callback(); // Deterministically interleave a newer command with a mode read.
    }
    return fixture::autonomous;
}
}

using robot::subsystems::Claw;
using robot::subsystems::ClawPosition;

void expect(Claw& claw, ClawPosition position, bool value) {
    assert(claw.position() == position);
    claw.serviceOutput(); // Firmware's persistent output task runs this each 10 ms.
    assert(pros::adi::valveWrites.back().port == 'H');
    assert(pros::adi::valveWrites.back().value == value);
}

int main() {
    // P3's replacement motor has its own adapter. The disabled legacy pneumatic
    // instance must leave H untouched, including during startup.
    {
        const auto writes = pros::adi::valveWrites.size();
        const auto tasks = pros::c::createdTasks;
        Claw disabled({.enabled = false});
        disabled.initialize();
        disabled.open(); disabled.close(); disabled.toggle();
        disabled.beginDriverControl(false);
        assert(!disabled.updateDriverInput(true, true));
        disabled.beginAutonomousControl();
        fixture::autonomous = true;
        disabled.openIn(0); disabled.closeIn(0);
        assert(!disabled.scheduledPending() && !disabled.service(1000));
        assert(disabled.armAutomaticRelease() == 0);
        disabled.serviceOutput();
        assert(pros::adi::valveWrites.size() == writes);
        assert(pros::c::createdTasks == tasks);
        fixture::autonomous = false;
    }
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
    claw.serviceOutput();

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

    // Tickets are opt-in; all normal commands retain priority without a height
    // gate. Commanded position changes before the single output pump writes H.
    Claw released;
    released.initialize();
    released.beginAutonomousControl();
    assert(released.armAutomaticRelease() == 0); // Disabled/driver mode cannot arm.
    fixture::autonomous = true;
    auto ticket = released.armAutomaticRelease();
    assert(ticket != 0 && released.automaticReleaseCurrent(ticket));
    writes = pros::adi::valveWrites.size();
    assert(released.openAutomaticRelease(ticket));
    assert(released.position() == ClawPosition::Open);
    assert(pros::adi::valveWrites.size() == writes); // Publication never writes the device.
    assert(!released.openAutomaticRelease(ticket)); // One-shot, before or after output.
    expect(released, ClawPosition::Open, true);
    assert(pros::adi::valveWrites.size() == writes + 1);
    assert(released.automaticReleaseApplied(ticket));
    // The same-revision written state must remain recognizable while the
    // output task is between retiring cancellation and publishing its ack.
    assert(released.automaticReleaseQueued(ticket));
    released.cancelAutomaticRelease();
    expect(released, ClawPosition::Open, true); // Already applied auto-open is not undone.
    released.close();
    assert(!released.automaticReleaseQueued(ticket)); // A later explicit command supersedes it.
    expect(released, ClawPosition::Closed, false);

    for (int supersede = 0; supersede < 3; ++supersede) {
        ticket = released.armAutomaticRelease();
        if (supersede == 0) released.close(); // Same-position close still supersedes.
        if (supersede == 1) released.open();
        if (supersede == 2) released.toggle();
        assert(!released.automaticReleaseCurrent(ticket));
        assert(!released.openAutomaticRelease(ticket));
        released.close(); released.serviceOutput();
    }
    ticket = released.armAutomaticRelease();
    const auto newer = released.armAutomaticRelease();
    assert(newer != ticket);
    released.cancelAutomaticRelease(ticket);
    assert(released.automaticReleaseCurrent(newer)); // Stale cancel cannot cancel new arm.
    released.cancelAutomaticRelease(newer);
    assert(!released.openAutomaticRelease(newer));

    // Timed commands keep their existing API and supersede an old height event.
    released.close(); released.serviceOutput();
    ticket = released.armAutomaticRelease();
    released.closeIn(20);
    assert(!released.automaticReleaseCurrent(ticket) && !released.openAutomaticRelease(ticket));
    assert(!released.service(1000));
    assert(released.service(1020));
    expect(released, ClawPosition::Closed, false);
    released.openIn(20);
    ticket = released.armAutomaticRelease(); // Conversely, this new event replaces the timer.
    assert(!released.scheduledPending() && !released.service(2000));
    assert(released.automaticReleaseCurrent(ticket));
    released.cancelAutomaticRelease(ticket);
    expect(released, ClawPosition::Closed, false);

    // A direct close arriving after ticket validation but before publication
    // must beat the automatic open's compare/exchange, including same-position close.
    ticket = released.armAutomaticRelease();
    fixture::beforeModeRead = [&] { released.close(); };
    assert(!released.openAutomaticRelease(ticket));
    expect(released, ClawPosition::Closed, false);

    // A new arm must not convert the previous queued open to an ordinary open.
    ticket = released.armAutomaticRelease();
    assert(released.openAutomaticRelease(ticket));
    const auto replacement = released.armAutomaticRelease();
    assert(released.automaticReleaseCurrent(replacement));
    expect(released, ClawPosition::Closed, false);
    released.cancelAutomaticRelease(ticket);
    assert(released.automaticReleaseCurrent(replacement));
    released.cancelAutomaticRelease();

    // All three cancellation paths discard queued, unapplied automatic output.
    for (int cancellation = 0; cancellation < 4; ++cancellation) {
        released.close(); released.serviceOutput();
        ticket = released.armAutomaticRelease();
        assert(released.openAutomaticRelease(ticket));
        writes = pros::adi::valveWrites.size();
        if (cancellation == 0) released.cancelAutomaticRelease();
        if (cancellation == 1) released.cancelAutomaticRelease(ticket);
        if (cancellation == 2) fixture::autonomous = false;
        if (cancellation == 3) released.close();
        released.serviceOutput();
        assert(released.position() == ClawPosition::Closed);
        assert(pros::adi::valveWrites.size() == writes);
        fixture::autonomous = true;
        assert(!released.openAutomaticRelease(ticket));
    }

    // A newer close while the writer checks mode prevents any automatic valve
    // write; the pending source flag is not stripped before this final check.
    ticket = released.armAutomaticRelease();
    assert(released.openAutomaticRelease(ticket));
    fixture::beforeModeRead = [&] { released.close(); };
    writes = pros::adi::valveWrites.size();
    released.serviceOutput();
    assert(pros::adi::valveWrites.size() == writes);
    expect(released, ClawPosition::Closed, false);

    ticket = released.armAutomaticRelease();
    fixture::autonomous = false;
    released.serviceOutput(); // Disarms even before a threshold has fired.
    fixture::autonomous = true;
    assert(!released.openAutomaticRelease(ticket));

    // Driver handoff invalidates both armed and queued release states. Held B
    // is still consumed at entry; the next fresh B works immediately.
    for (bool queued : {false, true}) {
        released.beginAutonomousControl();
        released.close(); released.serviceOutput();
        ticket = released.armAutomaticRelease();
        if (queued) assert(released.openAutomaticRelease(ticket));
        pros::c::currentTask = &driverTask;
        released.beginDriverControl(true);
        assert(released.armAutomaticRelease() == 0); // Owner check, even if mode flag lags.
        assert(!released.updateDriverInput(true, true));
        expect(released, ClawPosition::Closed, false);
        released.updateDriverInput(true, false);
        assert(released.updateDriverInput(true, true));
        expect(released, ClawPosition::Open, true);
        pros::c::currentTask = &oldAutonTask;
        assert(!released.openAutomaticRelease(ticket));
        released.close(); // Stale task cannot override driver intent.
        expect(released, ClawPosition::Open, true);
        pros::c::currentTask = &driverTask;
    }
    const auto tasks = pros::c::createdTasks;
    released.initialize();
    assert(pros::c::createdTasks == tasks); // One persistent writer per initialized claw.
    std::puts("Manual claw: edges, ownership, queued output, ticket priority and cancellation: PASS");
}
