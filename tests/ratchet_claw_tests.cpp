// Exercise the production P3 adapter; no robot or motor is connected.
#include <cassert>
#include <cstdio>
#include <limits>
#include "pros/adi.hpp"
#include "pros/rtos.h"
#include "subsystems/ratchet_claw.hpp"

namespace fixture { inline bool driver = true, autonomous = false; }
namespace robot {
bool driverEnabled() { return fixture::driver; }
bool autonomousEnabled() { return fixture::autonomous; }
}

using robot::subsystems::RatchetClaw;
namespace motors = pros::motor_test;

void beginDriver(RatchetClaw& claw, bool intake, bool open) {
    claw.beginDriverControl(intake, open);
    claw.service();
}
void updateDriver(RatchetClaw& claw, bool enabled, bool intake, bool open) {
    claw.updateDriverInput(enabled, intake, open);
    claw.service();
}
void stop(RatchetClaw& claw) {
    claw.stop();
    claw.service();
}

void expect(const RatchetClaw& claw, bool intaking, int voltage) {
    assert(claw.intaking() == intaking);
    assert(motors::voltage() == voltage);
    assert(motors::velocity() == 0);
    assert(motors::commands.back().calledBrake == (voltage == 0));
    assert(!motors::brakeWrites.empty());
    assert(motors::brakeWrites.back().mode == pros::MotorBrake::hold);
}

void testAutonomousClaw(RatchetClaw& claw) {
    using Limit = RatchetClaw::IntakeLimit;
    assert(!claw.intake() && !claw.outtake());
    fixture::driver = false;
    fixture::autonomous = true;
    pros::c::nowMs = 10000;
    assert(claw.outtake());
    expect(claw, false, 0); // Only the output task can write a new command.
    claw.service();
    expect(claw, false, -12000);
    assert(claw.opening());
    motors::currentMa = 2000;
    for (unsigned i = 0; i < 400; ++i) {
        pros::c::nowMs += 10;
        claw.service();
        expect(claw, false, -12000); // No dwell cutoff or timeout on outtake.
    }
    assert(claw.intake());
    claw.service();
    expect(claw, true, 12000);
    const auto start = pros::c::nowMs;
    for (unsigned elapsed = 10; elapsed < 160; elapsed += 10) {
        pros::c::nowMs = start + elapsed;
        assert(claw.intake()); // Idempotent: doesn't reset the current timer.
        claw.service();
        expect(claw, true, 12000);
    }
    pros::c::nowMs = start + 160;
    claw.service();
    expect(claw, true, 3000);
    assert(claw.intakeLimit() == Limit::CurrentWall);
    motors::currentMa = 10;
    pros::c::nowMs += 10;
    claw.service();
    expect(claw, true, 3000);
    // Not a one-way latch: a claw that turns freely for 100 ms returns to full voltage.
    for (unsigned i = 0; i < 9; ++i) {
        pros::c::nowMs += 10;
        claw.service();
        expect(claw, true, 3000);
    }
    pros::c::nowMs += 10;
    claw.service();
    expect(claw, true, 12000);
    assert(claw.intakeLimit() == Limit::None);
    // intakeOverride(): full voltage with no current trip, for as long as it is commanded.
    assert(claw.intakeOverride());
    motors::currentMa = 2500;
    for (unsigned i = 0; i < 100; ++i) {
        pros::c::nowMs += 10;
        claw.service();
        expect(claw, true, 12000);
        assert(claw.intakeLimit() == Limit::None && claw.intakeCurrentMa() == 2500);
    }
    assert(claw.intakeOverride()); // Idempotent.
    // A plain intake() goes back to the current-limited behaviour and trips as usual.
    assert(claw.intake());
    const auto limited = pros::c::nowMs;
    claw.service();
    expect(claw, true, 12000);
    for (unsigned elapsed = 10; elapsed < 160; elapsed += 10) {
        pros::c::nowMs = limited + elapsed;
        claw.service();
        expect(claw, true, 12000);
    }
    pros::c::nowMs = limited + 160;
    claw.service();
    expect(claw, true, 3000);
    assert(claw.intakeLimit() == Limit::CurrentWall);
    // The override takes over even from the 3 V hold: straight back to 12 V.
    assert(claw.intakeOverride());
    pros::c::nowMs += 10;
    claw.service();
    expect(claw, true, 12000);
    assert(claw.intakeLimit() == Limit::None);
    motors::currentMa = 10;
    assert(claw.outtake());
    claw.service();
    expect(claw, false, -12000);
    fixture::autonomous = false;
    claw.service();
    expect(claw, false, 0);
    fixture::autonomous = true;
    claw.service();
    expect(claw, false, 0); // A later autonomous enable does not resume reverse.

    assert(claw.outtake());
    claw.service();
    expect(claw, false, -12000);
    assert(claw.intake());
    assert(claw.outtake());
    claw.stop();
    claw.service();
    expect(claw, false, 0); // Stop supersedes queued intents.

    assert(claw.outtake());
    claw.service();
    motors::installed = false;
    claw.service();
    expect(claw, false, 0);
    motors::installed = true;
    claw.service();
    expect(claw, false, 0); // Disconnect revokes the original request.

    assert(claw.intake());
    claw.service();
    expect(claw, true, 12000);
    pros::c::nowMs += 100;
    motors::currentMa = std::numeric_limits<std::int32_t>::max();
    claw.service();
    expect(claw, false, 0);
    motors::currentMa = 0;
    claw.service();
    expect(claw, false, 0);
    assert(claw.outtake());
    claw.service();
    expect(claw, false, -12000);
    fixture::autonomous = false;
    fixture::driver = true;
    beginDriver(claw, false, true); // Stale auton outtake cannot win driver handoff.
    updateDriver(claw, true, false, true);
    expect(claw, false, 0);
    updateDriver(claw, true, false, false);
    updateDriver(claw, true, false, true);
    expect(claw, false, -12000);
    stop(claw);
}

void testOpen(RatchetClaw& claw) {
    const auto buttons = [&](bool open, bool intake = false, bool enabled = true) {
        updateDriver(claw, enabled, intake, open);
    };
    beginDriver(claw, false, true);
    buttons(true); expect(claw, false, 0); // Held on entry cannot start movement.
    buttons(false);
    buttons(false, true); expect(claw, true, 12000);
    buttons(true); expect(claw, false, -12000); // R2 immediately replaces intake.
    for (int i = 0; i < 1000; ++i) {
        buttons(true); expect(claw, false, -12000); // No timer or stall cutoff.
    }
    buttons(true, true); expect(claw, false, -12000); // R2 owns opening while held.
    buttons(false, true); expect(claw, false, 0); // Release stops and holds.
    buttons(false, true); expect(claw, false, 0); // No queued intake press.
    buttons(false);
    buttons(false, true); expect(claw, true, 12000); // Fresh R1 press starts intake.
    buttons(true); expect(claw, false, -12000);
    buttons(false); expect(claw, false, 0); // A short tap does not latch open.

    buttons(true); expect(claw, false, -12000);
    motors::installed = false;
    buttons(true); expect(claw, false, 0);
    motors::installed = true;
    buttons(true); expect(claw, false, 0); // Reconnect requires release.
    buttons(false);
    buttons(true); expect(claw, false, -12000);
    buttons(true, false, false); expect(claw, false, 0); // Lost controller link.
    buttons(true); expect(claw, false, 0);
    buttons(false);

    buttons(true, true); expect(claw, false, -12000); // R2 wins simultaneous presses.
    fixture::driver = false;
    buttons(true, true); expect(claw, false, 0);
    fixture::driver = true;
    buttons(true, true); expect(claw, false, 0);
}

void testCurrentWall(RatchetClaw& claw) {
    using Limit = RatchetClaw::IntakeLimit;
    beginDriver(claw, false, false);
    // Cross the 32-bit boundary during spin-up to test elapsed-time arithmetic.
    const auto started = std::numeric_limits<std::uint32_t>::max() - 50;
    auto sample = [&](uint32_t elapsed, int current, bool r1 = true, bool r2 = false) {
        pros::c::nowMs = started + elapsed;
        motors::currentMa = current;
        updateDriver(claw, true, r1, r2);
    };
    sample(0, 2200); expect(claw, true, 12000);
    sample(90, 2200); expect(claw, true, 12000);
    assert(claw.intakeCurrentMa() < 0 && claw.intakeLimit() == Limit::None);
    sample(100, 1100); expect(claw, true, 12000);
    sample(120, 999); expect(claw, true, 12000); // A brief spike cannot trip.

    sample(130, 1000);
    sample(190, 1000); expect(claw, true, 12000); // A sampling gap resets the dwell.
    for (uint32_t time = 200; time <= 240; time += 10) {
        sample(time, 1000);
        expect(claw, true, 12000);
    }
    sample(250, 1000); // Equality qualifies after 60 ms of sustained readings.
    expect(claw, true, 3000);
    assert(claw.intakeLimit() == Limit::CurrentWall && claw.intakeCurrentMa() == 1000);
    sample(260, 0); expect(claw, true, 3000);
    sample(310, 0, false); expect(claw, true, 3000); // A short dip, a sampling gap and letting go don't reboost.
    sample(311, 0); expect(claw, false, 0); // R1 still toggles off.
    sample(312, 0, false);
    sample(313, 0); expect(claw, true, 12000); // A fresh intake starts at full voltage.
    for (uint32_t time = 413; time <= 473; time += 10) sample(time, 1500);
    expect(claw, true, 3000);
    sample(480, 2000, true, true); expect(claw, false, -12000); // R2 overrides retention.
    sample(490, 2000, true, true); expect(claw, false, -12000); // No wall on opening.
    sample(500, 2000, true); expect(claw, false, 0);
    sample(510, 0, false);
    sample(520, 0); expect(claw, true, 12000);
    for (uint32_t time = 620; time <= 680; time += 10) sample(time, 1500);
    expect(claw, true, 3000);
    // Retention is not a one-way latch. A grip (stalled at 3 V, above the
    // 250 mA release threshold) keeps holding at 3 V for as long as it lasts.
    for (uint32_t time = 690; time <= 790; time += 10) { sample(time, 600); expect(claw, true, 3000); }
    assert(claw.intakeLimit() == Limit::CurrentWall);
    // A dip shorter than the 100 ms release window does not reboost.
    for (uint32_t time = 800; time <= 880; time += 10) { sample(time, 100); expect(claw, true, 3000); }
    sample(890, 250); expect(claw, true, 3000); // Equality still counts as loaded: the window restarts.
    for (uint32_t time = 900; time <= 990; time += 10) { sample(time, 249); expect(claw, true, 3000); }
    sample(1000, 249); expect(claw, true, 12000); // Free for 100 ms: back to full voltage.
    assert(claw.intakeLimit() == Limit::None);
    sample(1090, 2200); expect(claw, true, 12000); // A fresh spin-up window ignores the inrush,
    for (uint32_t time = 1100; time <= 1150; time += 10) { sample(time, 1500); expect(claw, true, 12000); }
    sample(1160, 1500); expect(claw, true, 3000); // and a sustained wall trips again.
    assert(claw.intakeLimit() == Limit::CurrentWall);
    sample(1170, std::numeric_limits<std::int32_t>::max());
    expect(claw, false, 0);
    assert(claw.intakeLimit() == Limit::CurrentUnavailable && claw.intakeCurrentMa() < 0);
    sample(1180, 0); expect(claw, false, 0); // Do not restart if feedback returns.
    motors::currentMa = 0;
}

void testDriverInputExpiry(RatchetClaw& claw) {
    beginDriver(claw, false, false);
    updateDriver(claw, true, false, true);
    expect(claw, false, -12000);
    pros::c::nowMs += 51;
    claw.service();
    expect(claw, false, 0);
    updateDriver(claw, true, false, true);
    expect(claw, false, 0); // A stale held button cannot restart the output task.
    updateDriver(claw, true, false, false);
    updateDriver(claw, true, false, true);
    expect(claw, false, -12000);
    stop(claw);
}

int main() {
    const auto tasks = pros::c::createdTasks;
    const auto valves = pros::adi::valveWrites.size();
    RatchetClaw claw;
    assert(motors::constructions.empty()); // No device work before initialize().
    assert(!claw.connected() && !claw.intaking());
    stop(claw);
    beginDriver(claw, false, false);
    updateDriver(claw, true, true, false);
    assert(!claw.intaking() && motors::commands.empty());

    claw.initialize();
    assert(motors::constructions.size() == 1);
    assert(motors::constructions.front().port == 3);
    assert(motors::constructions.front().gears == pros::MotorGears::green);
    assert(claw.connected());
    expect(claw, false, 0);
    claw.initialize();
    assert(motors::constructions.size() == 1); // Idempotent device setup.

    beginDriver(claw, false, false);
    expect(claw, false, 0);
    updateDriver(claw, true, true, false);
    expect(claw, true, 12000);
    for (int i = 0; i < 100; ++i) {
        updateDriver(claw, true, true, false);
        expect(claw, true, 12000); // A held B is one press, not a rapid toggle.
    }
    updateDriver(claw, true, false, false);
    expect(claw, true, 12000); // Releasing B does not stop intake.
    updateDriver(claw, true, true, false);
    expect(claw, false, 0); // The next press stops and holds; it never reverses open.
    updateDriver(claw, true, false, false);
    updateDriver(claw, true, true, false);
    expect(claw, true, 12000);

    stop(claw);
    expect(claw, false, 0);
    updateDriver(claw, true, true, false);
    expect(claw, false, 0);
    updateDriver(claw, true, false, false);
    updateDriver(claw, true, true, false);
    expect(claw, true, 12000);

    // The caller's gate and actual competition mode each independently stop it.
    updateDriver(claw, false, true, false);
    expect(claw, false, 0);
    updateDriver(claw, true, true, false);
    expect(claw, false, 0);
    updateDriver(claw, true, false, false);
    updateDriver(claw, true, true, false);
    expect(claw, true, 12000);
    fixture::driver = false;
    updateDriver(claw, true, true, false);
    expect(claw, false, 0);
    fixture::driver = true;
    beginDriver(claw, true, false);
    updateDriver(claw, true, true, false);
    expect(claw, false, 0);
    updateDriver(claw, true, false, false);
    updateDriver(claw, true, true, false);
    expect(claw, true, 12000);

    beginDriver(claw, true, false); // Re-entering driver mode discards the latch.
    expect(claw, false, 0);
    updateDriver(claw, true, true, false);
    expect(claw, false, 0);
    updateDriver(claw, true, false, false);
    updateDriver(claw, true, true, false);
    expect(claw, true, 12000);
    beginDriver(claw, false, false);
    expect(claw, false, 0);

    motors::installed = false;
    assert(!claw.connected());
    updateDriver(claw, true, true, false);
    expect(claw, false, 0);
    motors::installed = true;
    updateDriver(claw, true, true, false);
    expect(claw, false, 0);
    updateDriver(claw, true, false, false);
    updateDriver(claw, true, true, false);
    expect(claw, true, 12000);
    motors::installed = false;
    updateDriver(claw, true, false, false);
    expect(claw, false, 0);
    motors::installed = true;

    // A reversed port still maps intake and opening to opposite voltage commands.
    RatchetClaw reversed({.port = 3, .reversed = true, .intakeVoltageMv = 6500, .openVoltageMv = 8000});
    reversed.initialize();
    assert(motors::constructions.back().port == -3);
    assert(motors::constructions.back().gears == pros::MotorGears::green);
    beginDriver(reversed, false, false);
    updateDriver(reversed, true, true, false);
    expect(reversed, true, 6500);
    updateDriver(reversed, true, false, false);
    updateDriver(reversed, true, true, false);
    expect(reversed, false, 0);

    updateDriver(reversed, true, false, true);
    expect(reversed, false, -8000);
    assert(motors::commands.back().port == -3);
    stop(reversed);

    testOpen(claw);
    testCurrentWall(claw);
    testDriverInputExpiry(claw);
    testAutonomousClaw(claw);
    for (const auto& write : motors::commands)
        assert(write.voltage == 0 || write.voltage == 12000 || write.voltage == 6500 || write.voltage == 3000 ||
               write.voltage == -12000 || write.voltage == -8000);
    for (const auto& write : motors::brakeWrites) assert(write.mode == pros::MotorBrake::hold);
    assert(pros::c::createdTasks == tasks); // No dedicated motor-output task.
    assert(pros::adi::valveWrites.size() == valves); // P3 does not touch old ADI H.
    std::puts("Ratchet claw: P3 retention, autonomous outtake latch, driver release, and mode gates: PASS");
}
