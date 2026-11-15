// Run the actual opcontrol() body with host inputs and the actual claw adapter.
// No robot connection or device actuation is involved.
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>
#include "subsystems/claw.hpp"
#include "subsystems/toggle_pistons.hpp"

namespace fixture {
struct Input {
    bool enabled = true, b = false, r1 = false, r2 = false;
    bool l1 = false, l2 = false;
    int throttle = 0, steer = 0;
};
struct Snapshot {
    robot::subsystems::ClawPosition claw;
    bool homeActive;
    unsigned hWrites;
};
inline std::vector<Input> inputs;
inline std::vector<Snapshot> snapshots;
inline unsigned index = 0, driveUpdates = 0, liftUpdates = 0, homeStarts = 0;
inline bool handoffOk = true, homeActive = false;
inline Input disabled{.enabled = false};
inline const Input& current() { return index < inputs.size() ? inputs[index] : disabled; }
inline unsigned hWrites() {
    unsigned count = 0;
    for (const auto& write : pros::adi::valveWrites) if (write.port == 'H') ++count;
    return count;
}
void advance();
}

namespace pros {
enum Digital { E_CONTROLLER_DIGITAL_B, E_CONTROLLER_DIGITAL_R1, E_CONTROLLER_DIGITAL_R2,
               E_CONTROLLER_DIGITAL_L1, E_CONTROLLER_DIGITAL_L2, E_CONTROLLER_DIGITAL_A, E_CONTROLLER_DIGITAL_X };
enum Analog { E_CONTROLLER_ANALOG_LEFT_Y, E_CONTROLLER_ANALOG_RIGHT_X };
enum Brake { E_MOTOR_BRAKE_COAST };
inline std::uint32_t millis() { return fixture::index * 10; }
inline void delay(unsigned) { fixture::advance(); }
struct Task { static void delay_until(std::uint32_t*, unsigned) { fixture::advance(); } };
namespace competition { inline bool is_connected() { return true; } }
}
struct Controller {
    int get_digital(pros::Digital button) const {
        const auto& input = fixture::current();
        switch (button) {
            case pros::E_CONTROLLER_DIGITAL_B: return input.b;
            case pros::E_CONTROLLER_DIGITAL_R1: return input.r1;
            case pros::E_CONTROLLER_DIGITAL_R2: return input.r2;
            case pros::E_CONTROLLER_DIGITAL_L1: return input.l1;
            case pros::E_CONTROLLER_DIGITAL_L2: return input.l2;
            default: return 0; // A / X: never pressed in this fixture
        }
        return 0;
    }
    int get_analog(pros::Analog axis) const {
        return axis == pros::E_CONTROLLER_ANALOG_LEFT_Y ? fixture::current().throttle : fixture::current().steer;
    }
} controller;
struct Chassis {
    void cancelAllMotions() {}
    void setBrakeMode(pros::Brake) {}
} chassis;
namespace cfg { inline constexpr int JOYSTICK_DEADBAND = 5; }
namespace drive_bringup { inline constexpr unsigned updateMs = 10; }
// The merged alignment display is optional; this fixture exercises normal driver mode.
inline constexpr bool DRIVER_SETUP_ALIGNMENT = false;
inline void driverAlignmentTick(bool = false) {}
namespace ui {
enum Tab { TAB_ALIGN };
inline void setTab(Tab) {}
}
inline constexpr const char* DRIVER_SKILLS_AUTON = ""; // off in this fixture: pure driver loop
namespace robot {
inline bool testAutonActive() { return false; }
bool autonomousEnabled() { return false; }
inline bool startDriverSkillsAuton() { return false; }
inline void stopTestAuton() {}
}
namespace motiontest {
inline bool prepareDriver() { return fixture::handoffOk; }
inline void driverArcade(int, int) { ++fixture::driveUpdates; }
}
namespace cascade_manual {
struct DriverInputs { bool enabled, positive, negative; };
}
namespace cascade_bringup {
inline void updateDriverInputs(cascade_manual::DriverInputs inputs, bool homePressed) {
    ++fixture::liftUpdates;
    if (homePressed && inputs.enabled && !inputs.positive && !inputs.negative) {
        fixture::homeActive = !fixture::homeActive;
        ++fixture::homeStarts;
    }
    if (!inputs.enabled || inputs.positive || inputs.negative) fixture::homeActive = false;
}
inline bool returnHomeActive() { return fixture::homeActive; }
}
robot::subsystems::Claw manualClaw;
robot::subsystems::TogglePistons togglePistons;
inline bool driverEnabled() { return fixture::current().enabled; }
inline void cancelRoutine() {}
inline void stopAll() { fixture::homeActive = false; }

void fixture::advance() {
    manualClaw.serviceOutput(); // Pump the real output owner's next tick.
    snapshots.push_back({manualClaw.position(), homeActive, hWrites()});
    ++index;
    assert(index < 1000); // A stuck loop fails instead of hanging a test run.
}

// Generated directly from src/main.cpp; this is not a reimplementation.
#include "opcontrol_under_test.inc"

using robot::subsystems::ClawPosition;
void run(std::vector<fixture::Input> inputs, bool handoff = true, bool startOpen = false) {
    fixture::inputs = std::move(inputs);
    fixture::snapshots.clear(); fixture::index = fixture::driveUpdates = fixture::liftUpdates = fixture::homeStarts = 0;
    fixture::handoffOk = handoff; fixture::homeActive = false;
    if (startOpen) manualClaw.open(); else manualClaw.close();
    manualClaw.serviceOutput();
    pros::adi::valveWrites.clear();
    opcontrol();
}
void expect(unsigned index, ClawPosition position, unsigned writes) {
    assert(index < fixture::snapshots.size());
    assert(fixture::snapshots[index].claw == position);
    assert(fixture::snapshots[index].hWrites == writes);
}
bool serviceClaw(std::uint32_t now) {
    const bool fired = manualClaw.service(now);
    manualClaw.serviceOutput(); // Scheduled intent and actual valve output are separate.
    return fired;
}
int main() {
    manualClaw.initialize(); togglePistons.initialize();
    run({{}, {.r1=true}, {.b=true,.r1=true}, {.b=true,.r1=true}, {}, {.b=true}});
    expect(0,ClawPosition::Closed,0);
    expect(1,ClawPosition::Open,1); // R1 still opens once at the start.
    expect(2,ClawPosition::Closed,2); // B closes even during active return.
    expect(3,ClawPosition::Closed,2); // No automatic reopening or held-repeat.
    expect(5,ClawPosition::Open,3);
    assert(fixture::homeStarts == 1 && fixture::snapshots[2].homeActive);

    run({{}, {.b=true,.r1=true}, {.b=true,.r1=true}}, true, true);
    expect(1,ClawPosition::Closed,1); // Simultaneous B wins over R1's startup-open.
    expect(2,ClawPosition::Closed,1);
    assert(fixture::homeStarts == 1);

    run({{}, {.b=true,.l1=true}, {.l1=true}, {.b=true,.l2=true}});
    expect(1,ClawPosition::Open,1);
    expect(3,ClawPosition::Closed,2); // Both manual lift directions leave B usable.

    run({{}, {.b=true,.r1=true,.r2=true,.l1=true,.throttle=100}, {}, {.b=true}}, false);
    expect(1,ClawPosition::Open,1);
    expect(3,ClawPosition::Closed,2);
    assert(fixture::driveUpdates == 0 && fixture::liftUpdates == 0 && fixture::homeStarts == 0);
    for (const auto& write : pros::adi::valveWrites) assert(write.port == 'H');

    run({{.b=true}, {.b=true}, {}, {.b=true}});
    expect(0,ClawPosition::Closed,0);
    expect(1,ClawPosition::Closed,0); // A button already held on entry is not a new press.
    expect(3,ClawPosition::Open,1);
    fixture::inputs = {{.b=true}, {.b=true}, {}, {.b=true}};
    fixture::index=0; fixture::snapshots.clear(); pros::adi::valveWrites.clear();
    opcontrol(); // Re-entry retains open command and requires release/new press.
    expect(0,ClawPosition::Open,0);
    expect(3,ClawPosition::Closed,1);

    run({{.enabled=false,.b=true,.r1=true}});
    assert(pros::adi::valveWrites.empty());
    assert(fixture::driveUpdates == 0 && fixture::liftUpdates == 0);

    // Scheduled open/close for routes: fires on service() once due, i.e. during the motion the route is blocked in.
    manualClaw.beginAutonomousControl(); manualClaw.close(); manualClaw.serviceOutput(); pros::adi::valveWrites.clear();
    manualClaw.openIn(200);
    assert(manualClaw.scheduledPending() && !serviceClaw(1000)); // first service stamps due = 1200
    assert(!serviceClaw(1199) && manualClaw.position() == ClawPosition::Closed && pros::adi::valveWrites.empty());
    assert(serviceClaw(1200) && manualClaw.position() == ClawPosition::Open && pros::adi::valveWrites.size() == 1);
    assert(!serviceClaw(5000) && !manualClaw.scheduledPending()); // one-shot
    manualClaw.closeIn(0); assert(serviceClaw(6000) && manualClaw.position() == ClawPosition::Closed); // zero delay: next tick
    manualClaw.openIn(50); manualClaw.closeIn(50); // a new call replaces the pending one
    assert(!serviceClaw(7000) && serviceClaw(7050) && manualClaw.position() == ClawPosition::Closed);
    manualClaw.openIn(50); manualClaw.cancelScheduled(); assert(!serviceClaw(9000) && manualClaw.position() == ClawPosition::Closed);
    manualClaw.openIn(10); manualClaw.beginDriverControl(false); // driver entry drops it
    assert(!manualClaw.scheduledPending() && !serviceClaw(99999) && manualClaw.position() == ClawPosition::Closed);
    manualClaw.beginAutonomousControl(); manualClaw.openIn(1); // due across the millis rollover
    assert(!serviceClaw(0xfffffffeu) && serviceClaw(0) && manualClaw.position() == ClawPosition::Open);
    std::puts("Real driver B: R1 priority, in-transit toggles, lift/drive isolation, held edges, disable and scheduled open/close: PASS");
}
