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
    assert(!claw.autonomousCaptureConfirmed());
    const auto start = pros::c::nowMs;
    for (unsigned elapsed = 10; elapsed < 160; elapsed += 10) {
        pros::c::nowMs = start + elapsed;
        claw.service();
        expect(claw, true, 12000);
    }
    pros::c::nowMs = start + 160;
    claw.service();
    expect(claw, true, 12000); // Confirmed load does not reduce voltage.
    assert(claw.intakeLimit() == Limit::CurrentWall);
    assert(!claw.consumeDriverCapture()); // Autonomous capture cannot queue a driver lift.
    assert(claw.consumeAutonomousCapture());
    assert(!claw.consumeAutonomousCapture());
    assert(claw.autonomousCaptureConfirmed()); // Route read survives the assist consuming its edge.
    motors::currentMa = 10;
    pros::c::nowMs += 10;
    claw.service();
    expect(claw, true, 12000);
    assert(!claw.consumeAutonomousCapture()); // Still intaking, no second edge.
    assert(claw.autonomousCaptureConfirmed());

    assert(claw.intake()); // A repeat after confirmation starts a fresh attempt.
    assert(!claw.autonomousCaptureConfirmed());
    assert(!claw.consumeAutonomousCapture());
    expect(claw, true, 12000);
    const auto retry = pros::c::nowMs;
    for (unsigned elapsed = 0; elapsed <= 500; elapsed += 10) {
        pros::c::nowMs = retry + elapsed;
        claw.service();
        expect(claw, true, 12000); // No load: remain at full intake voltage.
        assert(!claw.autonomousCaptureConfirmed());
    }
    motors::currentMa = 2000;
    for (unsigned elapsed = 0; elapsed <= 60; elapsed += 10) {
        pros::c::nowMs = retry + 510 + elapsed;
        claw.service();
        expect(claw, true, 12000);
        assert(claw.autonomousCaptureConfirmed() == (elapsed == 60));
    }
    assert(claw.autonomousCaptureConfirmed());
    assert(claw.consumeAutonomousCapture());
    assert(!claw.consumeAutonomousCapture());
    assert(claw.outtake());
    assert(!claw.autonomousCaptureConfirmed()); // Revoked even before the next motor write.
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
    expect(claw, true, 12000);
    assert(claw.intakeLimit() == Limit::CurrentUnavailable);
    motors::currentMa = 0;
    claw.service();
    expect(claw, true, 12000);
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

void testAutonomousIntakeOverride(RatchetClaw& claw) {
    using Limit = RatchetClaw::IntakeLimit;
    assert(!claw.intakeOverride()); // No autonomous request from driver.
    fixture::driver = false;
    fixture::autonomous = true;
    motors::currentMa = 2000;
    assert(claw.intakeOverride());
    for (unsigned i = 0; i < 35; ++i) {
        pros::c::nowMs += 10;
        assert(claw.intakeOverride()); // Repeating the route call is idempotent.
        claw.service();
        expect(claw, true, 12000);
        assert(claw.intakeLimit() == Limit::None);
        assert(!claw.autonomousCaptureConfirmed() && !claw.consumeAutonomousCapture());
    }
    motors::currentMa = std::numeric_limits<std::int32_t>::max();
    claw.service();
    expect(claw, true, 12000); // Override only uses current as a diagnostic.
    assert(claw.intakeCurrentMa() < 0);

    motors::currentMa = 2000;
    assert(claw.intake()); // Same direction, but restore the normal current wall.
    const auto start = pros::c::nowMs;
    for (unsigned elapsed = 0; elapsed <= 160; elapsed += 10) {
        pros::c::nowMs = start + elapsed;
        claw.service();
        expect(claw, true, 12000);
        assert(claw.autonomousCaptureConfirmed() == (elapsed == 160));
    }
    assert(claw.autonomousCaptureConfirmed());
    assert(claw.intakeOverride());
    assert(!claw.autonomousCaptureConfirmed() && !claw.consumeAutonomousCapture());
    claw.service();
    expect(claw, true, 12000);
    fixture::autonomous = false;
    claw.service();
    expect(claw, false, 0);
    fixture::autonomous = true;
    claw.service();
    expect(claw, false, 0); // Disable did not merely pause the override.
    fixture::autonomous = false;
    fixture::driver = true;
    motors::currentMa = 0;
}

void testOpen(RatchetClaw& claw) {
    const auto buttons = [&](bool open, bool intake = false, bool enabled = true) {
        updateDriver(claw, enabled, intake, open);
    };
    beginDriver(claw, false, true);
    buttons(true); expect(claw, false, 0); // Held on entry cannot start movement.
    buttons(false);
    buttons(false, true); expect(claw, true, 12000);
    buttons(true); expect(claw, false, -12000); // R2 starts a timed pulse.
    const auto opened = pros::c::nowMs;
    pros::c::nowMs = opened + 500;
    buttons(false, true); expect(claw, false, -12000); // Release and R1 do not shorten it.
    pros::c::nowMs = opened + 999;
    buttons(false); expect(claw, false, -12000);
    pros::c::nowMs = opened + 1000;
    buttons(false); expect(claw, false, 0); // Exactly one second, then HOLD.
    buttons(false);
    buttons(false, true); expect(claw, true, 12000); // Fresh R1 press starts intake.
    buttons(true); expect(claw, false, -12000);
    buttons(false); expect(claw, false, -12000); // A short R2 tap still completes the pulse.
    pros::c::nowMs += 1000;
    buttons(false); expect(claw, false, 0);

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
    assert(!claw.consumeDriverCapture());

    sample(130, 1000);
    sample(190, 1000); expect(claw, true, 12000); // A sampling gap resets the dwell.
    for (uint32_t time = 200; time <= 240; time += 10) {
        sample(time, 1000);
        expect(claw, true, 12000);
    }
    sample(250, 1000); // Equality qualifies after 60 ms of sustained readings.
    expect(claw, true, 12000);
    assert(claw.intakeLimit() == Limit::CurrentWall && claw.intakeCurrentMa() == 1000);
    assert(claw.consumeDriverCapture());
    assert(!claw.consumeAutonomousCapture());
    assert(!claw.consumeDriverCapture()); // The capture edge is consumed once.
    sample(260, 0); expect(claw, true, 12000);
    assert(!claw.consumeDriverCapture());
    sample(310, 0, false); expect(claw, true, 12000); // Letting go keeps the intake latched.
    sample(311, 0); expect(claw, false, 0); // R1 still toggles off.
    sample(312, 0, false);
    sample(313, 0); expect(claw, true, 12000); // A fresh intake starts at full voltage.
    for (uint32_t time = 413; time <= 473; time += 10) sample(time, 1500);
    expect(claw, true, 12000);
    assert(claw.consumeDriverCapture()); // A second intake can lift.
    sample(480, 2000, true, true); expect(claw, false, -12000); // R2 overrides intake.
    sample(490, 2000, true, true); expect(claw, false, -12000); // No wall on opening.
    sample(500, 2000, true); expect(claw, false, -12000); // Release does not cancel the pulse.
    sample(1479, 0, true); expect(claw, false, -12000);
    sample(1480, 0, true); expect(claw, false, 0);
    sample(1481, 0, false);
    sample(1482, 0); expect(claw, true, 12000);
    for (uint32_t time = 1582; time <= 1642; time += 10) sample(time, 1500);
    expect(claw, true, 12000);
    sample(1652, std::numeric_limits<std::int32_t>::max());
    expect(claw, true, 12000);
    assert(claw.intakeLimit() == Limit::CurrentUnavailable && claw.intakeCurrentMa() < 0);
    assert(!claw.consumeDriverCapture()); // Cannot consume a stale confirmation.
    sample(1662, 0); expect(claw, true, 12000); // Current feedback does not limit voltage.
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
    testAutonomousIntakeOverride(claw);
    for (const auto& write : motors::commands)
        assert(write.voltage == 0 || write.voltage == 12000 || write.voltage == 6500 ||
               write.voltage == -12000 || write.voltage == -8000);
    for (const auto& write : motors::brakeWrites) assert(write.mode == pros::MotorBrake::hold);
    assert(pros::c::createdTasks == tasks); // No dedicated motor-output task.
    assert(pros::adi::valveWrites.size() == valves); // P3 does not touch old ADI H.
    std::puts("Ratchet claw: full-voltage intake, capture detection, outtake, and mode gates: PASS");
}
