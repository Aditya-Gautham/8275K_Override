// Exercise the production P3 adapter; no robot or motor is connected.
#include <cassert>
#include <cstdio>
#include "pros/adi.hpp"
#include "pros/rtos.h"
#include "subsystems/ratchet_claw.hpp"

namespace fixture { inline bool driver = true; }
namespace robot { bool driverEnabled() { return fixture::driver; } }

using robot::subsystems::RatchetClaw;
namespace motors = pros::motor_test;

void expect(const RatchetClaw& claw, bool intaking, int voltage) {
    assert(claw.intaking() == intaking);
    assert(motors::voltage() == voltage);
    assert(motors::velocity() == 0);
    assert(motors::commands.back().calledBrake == (voltage == 0));
    assert(!motors::brakeWrites.empty());
    assert(motors::brakeWrites.back().mode == pros::MotorBrake::hold);
}

void testOpen(RatchetClaw& claw) {
    const auto buttons = [&](bool open, bool intake = false, bool enabled = true) {
        claw.updateDriverInput(enabled, intake, open);
    };
    claw.beginDriverControl(false, true);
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

int main() {
    const auto tasks = pros::c::createdTasks;
    const auto valves = pros::adi::valveWrites.size();
    RatchetClaw claw;
    assert(motors::constructions.empty()); // No device work before initialize().
    assert(!claw.connected() && !claw.intaking());
    claw.stop();
    claw.beginDriverControl(false, false);
    claw.updateDriverInput(true, true, false);
    assert(!claw.intaking() && motors::commands.empty());

    claw.initialize();
    assert(motors::constructions.size() == 1);
    assert(motors::constructions.front().port == 3);
    assert(motors::constructions.front().gears == pros::MotorGears::green);
    assert(claw.connected());
    expect(claw, false, 0);
    claw.initialize();
    assert(motors::constructions.size() == 1); // Idempotent device setup.

    claw.beginDriverControl(false, false);
    expect(claw, false, 0);
    claw.updateDriverInput(true, true, false);
    expect(claw, true, 12000);
    for (int i = 0; i < 100; ++i) {
        claw.updateDriverInput(true, true, false);
        expect(claw, true, 12000); // A held B is one press, not a rapid toggle.
    }
    claw.updateDriverInput(true, false, false);
    expect(claw, true, 12000); // Releasing B does not stop intake.
    claw.updateDriverInput(true, true, false);
    expect(claw, false, 0); // The next press stops and holds; it never reverses open.
    claw.updateDriverInput(true, false, false);
    claw.updateDriverInput(true, true, false);
    expect(claw, true, 12000);

    claw.stop();
    expect(claw, false, 0);
    claw.updateDriverInput(true, true, false);
    expect(claw, false, 0);
    claw.updateDriverInput(true, false, false);
    claw.updateDriverInput(true, true, false);
    expect(claw, true, 12000);

    // The caller's gate and actual competition mode each independently stop it.
    claw.updateDriverInput(false, true, false);
    expect(claw, false, 0);
    claw.updateDriverInput(true, true, false);
    expect(claw, false, 0);
    claw.updateDriverInput(true, false, false);
    claw.updateDriverInput(true, true, false);
    expect(claw, true, 12000);
    fixture::driver = false;
    claw.updateDriverInput(true, true, false);
    expect(claw, false, 0);
    fixture::driver = true;
    claw.updateDriverInput(true, true, false);
    expect(claw, false, 0);
    claw.updateDriverInput(true, false, false);
    claw.updateDriverInput(true, true, false);
    expect(claw, true, 12000);

    claw.beginDriverControl(true, false); // Re-entering driver mode discards the latch.
    expect(claw, false, 0);
    claw.updateDriverInput(true, true, false);
    expect(claw, false, 0);
    claw.updateDriverInput(true, false, false);
    claw.updateDriverInput(true, true, false);
    expect(claw, true, 12000);
    claw.beginDriverControl(false, false);
    expect(claw, false, 0);

    motors::installed = false;
    assert(!claw.connected());
    claw.updateDriverInput(true, true, false);
    expect(claw, false, 0);
    motors::installed = true;
    claw.updateDriverInput(true, true, false);
    expect(claw, false, 0);
    claw.updateDriverInput(true, false, false);
    claw.updateDriverInput(true, true, false);
    expect(claw, true, 12000);
    motors::installed = false;
    claw.updateDriverInput(true, false, false);
    expect(claw, false, 0);
    motors::installed = true;

    // A reversed port still maps intake and opening to opposite voltage commands.
    RatchetClaw reversed({.port = 3, .reversed = true, .intakeVoltageMv = 6500, .openVoltageMv = 8000});
    reversed.initialize();
    assert(motors::constructions.back().port == -3);
    assert(motors::constructions.back().gears == pros::MotorGears::green);
    reversed.beginDriverControl(false, false);
    reversed.updateDriverInput(true, true, false);
    expect(reversed, true, 6500);
    reversed.updateDriverInput(true, false, false);
    reversed.updateDriverInput(true, true, false);
    expect(reversed, false, 0);

    reversed.updateDriverInput(true, false, true);
    expect(reversed, false, -8000);
    assert(motors::commands.back().port == -3);
    reversed.stop();

    testOpen(claw);
    for (const auto& write : motors::commands)
        assert(write.voltage == 0 || write.voltage == 12000 || write.voltage == 6500 ||
               write.voltage == -12000 || write.voltage == -8000);
    for (const auto& write : motors::brakeWrites) assert(write.mode == pros::MotorBrake::hold);
    assert(pros::c::createdTasks == tasks); // No dedicated motor-output task.
    assert(pros::adi::valveWrites.size() == valves); // P3 does not touch old ADI H.
    std::puts("Ratchet claw: P3 green, intake isolation, held -12 V release, Hold, and mode gates: PASS");
}
