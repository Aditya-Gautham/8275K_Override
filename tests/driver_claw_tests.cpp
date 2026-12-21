// Run the actual opcontrol() body with host inputs and the actual claw adapter.
// No robot connection or device actuation is involved.
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>
#include "pros/rtos.h"
#include "robot/driver_controls.hpp"
#include "robot/intake_lift_delay.hpp"
#include "subsystems/cascade.hpp"
#include "subsystems/cascade_config.hpp"
#include "subsystems/claw.hpp"
#include "subsystems/ratchet_claw.hpp"
#include "subsystems/toggle_pistons.hpp"

namespace fixture {
struct Input {
    bool enabled = true;
    int connected = 1; // Raw SDK status: 0 offline, 1 tethered, 2 radio; not bool.
    bool b = false, r1 = false, r2 = false;
    bool l1 = false, l2 = false;
    int throttle = 0, steer = 0;
    bool y = false;
    int clawCurrentMa = 0;
};
struct Snapshot {
    bool intaking;
    int voltage;
    int rpm;
    unsigned hWrites;
};
inline std::vector<Input> inputs;
inline std::vector<Snapshot> snapshots;
inline unsigned index = 0, driveUpdates = 0, liftUpdates = 0, homeStarts = 0;
inline unsigned liftUpUpdates = 0, liftDownUpdates = 0, captureLiftRequests = 0;
inline unsigned carryRequestedAt = 0;
inline bool handoffOk = true;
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
enum Digital { E_CONTROLLER_DIGITAL_B, E_CONTROLLER_DIGITAL_Y, E_CONTROLLER_DIGITAL_R1, E_CONTROLLER_DIGITAL_R2,
               E_CONTROLLER_DIGITAL_L1, E_CONTROLLER_DIGITAL_L2, E_CONTROLLER_DIGITAL_A, E_CONTROLLER_DIGITAL_X };
enum Analog { E_CONTROLLER_ANALOG_LEFT_Y, E_CONTROLLER_ANALOG_RIGHT_X };
inline std::uint32_t millis() { return fixture::index * 10; }
inline void delay(unsigned) { fixture::advance(); }
struct Task { static void delay_until(std::uint32_t*, unsigned) { fixture::advance(); } };
namespace competition { inline bool is_connected() { return true; } }
}
struct Controller {
    int is_connected() const { return fixture::current().connected; }
    int get_digital(pros::Digital button) const {
        const auto& input = fixture::current();
        switch (button) {
            case pros::E_CONTROLLER_DIGITAL_B: return input.b;
            case pros::E_CONTROLLER_DIGITAL_Y: return input.y;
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
    void setBrakeMode(pros::MotorBrake) {}
} chassis;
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
bool driverEnabled() { return fixture::current().enabled; }
inline bool startDriverSkillsAuton() { return false; }
inline void stopTestAuton() {}
}
namespace motiontest {
inline bool prepareDriver() { return fixture::handoffOk; }
inline void driverArcade(int throttle, int steer) {
    ++fixture::driveUpdates;
    const auto& input = fixture::current();
    assert(throttle == (std::abs(input.throttle) < 7 ? 0 : input.throttle));
    assert(steer == input.steer);
}
}
namespace cascade_bringup {
inline unsigned captureLiftGeneration() { return 1; }
inline bool returnHomeActive() { return false; }
inline void updateDriverInputs(const cascade_manual::DriverInputs& inputs, bool homePressed) {
    ++fixture::liftUpdates;
    if (homePressed) ++fixture::homeStarts;
    if (inputs.enabled && inputs.positive) ++fixture::liftUpUpdates;
    if (inputs.enabled && inputs.negative) ++fixture::liftDownUpdates;
}
inline bool moveToHeightInDriver(double height) {
    assert(height == 8);
    fixture::carryRequestedAt = pros::millis();
    ++fixture::captureLiftRequests;
    return true;
}
}
robot::subsystems::RatchetClaw ratchetClaw;
struct {
    robot::subsystems::RatchetClaw& claw() { return ratchetClaw; }
} superstructure;
robot::subsystems::TogglePistons togglePistons;
inline bool driverEnabled() { return robot::driverEnabled(); }
inline void cancelRoutine() {}
inline void stopAll() { ratchetClaw.stop(); ratchetClaw.service(); }

void fixture::advance() {
    pros::motor_test::currentMa = current().clawCurrentMa;
    ratchetClaw.service(); // The persistent output task consumes this driver sample.
    snapshots.push_back({ratchetClaw.intaking(), pros::motor_test::voltage(), pros::motor_test::velocity(), hWrites()});
    ++index;
    pros::c::nowMs += 10;
    assert(index < 1000); // A stuck loop fails instead of hanging a test run.
}

// Generated directly from src/main.cpp; this is not a reimplementation.
#include "opcontrol_under_test.inc"

using robot::subsystems::ClawPosition;
void run(std::vector<fixture::Input> inputs, bool handoff = true, unsigned expectedHomeStarts = 0,
         unsigned expectedCaptureLiftRequests = 0) {
    fixture::inputs = std::move(inputs);
    fixture::snapshots.clear(); fixture::index = fixture::driveUpdates = fixture::liftUpdates = fixture::homeStarts = 0;
    fixture::handoffOk = handoff; fixture::liftUpUpdates = fixture::liftDownUpdates = 0;
    fixture::captureLiftRequests = 0;
    fixture::carryRequestedAt = 0;
    pros::adi::valveWrites.clear();
    pros::motor_test::commands.clear();
    const auto started = pros::c::nowMs;
    opcontrol();
    // Match the simulator's synchronous API against the real driver task
    // and its production claw adapter on the same input stream.
    driver_controls::Controller simulated;
    unsigned homes = 0, raises = 0, lowers = 0;
    for (unsigned i = 0; i < fixture::snapshots.size(); ++i) {
        const auto& input = fixture::inputs[i];
        const bool linked = input.connected == 1 || input.connected == 2;
        const auto intent = simulated.update({linked, input.throttle, input.steer,
                                              input.l1, input.l2, input.b, input.r1, input.r2},
                                             started + i * 10);
        const int voltage = fixture::snapshots[i].voltage;
        assert(intent.claw * 12000 == voltage);
        assert(intent.throttle == (linked && std::abs(input.throttle) >= 7 ? input.throttle : 0));
        assert(intent.steer == (linked ? input.steer : 0));
        homes += intent.home;
        raises += intent.raise;
        lowers += intent.lower;
    }
    if (handoff) {
        assert(homes == fixture::homeStarts && raises == fixture::liftUpUpdates &&
               lowers == fixture::liftDownUpdates);
    }
    const auto idle = simulated.update({});
    assert(!idle.throttle && !idle.steer && !idle.home && !idle.raise && !idle.lower && !idle.claw);
    assert(simulated == driver_controls::Controller{});
    assert(!ratchetClaw.intaking() && pros::motor_test::voltage() == 0);
    for (const auto& write : pros::motor_test::commands) {
        assert(write.port == 3);
        assert(write.voltage == 0 || write.voltage == 12000 || write.voltage == -12000);
        assert(write.rpm == 0);
        assert(write.calledBrake == (write.voltage == 0));
    }
    assert(pros::adi::valveWrites.empty()); // Neither H nor G may actuate in driver.
    assert(fixture::homeStarts == expectedHomeStarts);
    assert(fixture::captureLiftRequests == expectedCaptureLiftRequests);
}
void expect(unsigned index, bool intaking, bool opening = false) {
    assert(index < fixture::snapshots.size());
    assert(fixture::snapshots[index].intaking == intaking);
    assert(fixture::snapshots[index].voltage == (opening ? -12000 : intaking ? 12000 : 0));
    assert(fixture::snapshots[index].rpm == 0);
    assert(fixture::snapshots[index].hWrites == 0);
}
void testDriverLoop() {
    ratchetClaw.initialize(); togglePistons.initialize();
    run({{.throttle=-7,.steer=127},{.throttle=-6,.steer=6},
         {.throttle=6,.steer=-6},{.l1=true,.l2=true,.throttle=7,.steer=-127}});
    run({{}, {.y=true}, {}});
    for (unsigned i=0; i<3; ++i) expect(i,false); // Y is unbound.

    // B remains independent of the claw: held entry/reconnect is ignored,
    // and each fresh press after a release requests exactly one lift return.
    run({{.b=true}, {.b=true}, {}, {.b=true}, {.b=true}, {.connected=0,.b=true},
         {.connected=2,.b=true}, {.connected=2}, {.connected=2,.b=true}}, true, 2);
    for (unsigned i=0; i<9; ++i) expect(i,false);

    run({{}, {.b=true,.r1=true}, {.b=true}}, true, 1);
    expect(1,true);
    expect(2,true);

    run({{}, {.r1=true}, {.r1=true}, {}, {.r1=true}});
    expect(0,false);
    expect(1,true);
    expect(2,true); // Holding R1 must not repeat the toggle.
    expect(3,true); // Releasing R1 keeps intake latched on.
    expect(4,false); // A second press turns it off without reverse/open.

    run({{}, {.r1=true,.l1=true}, {.l1=true}, {.r1=true,.l2=true}});
    expect(1,true);
    expect(2,true);
    expect(3,false); // Both manual lift directions leave R1 usable.
    assert(fixture::liftUpUpdates == 2 && fixture::liftDownUpdates == 1);

    run({{}, {.r1=true,.l1=true,.throttle=100}, {}, {.r1=true}}, false);
    expect(1,true);
    expect(2,true);
    expect(3,false);
    assert(fixture::driveUpdates == 0 && fixture::liftUpdates == 0 && fixture::homeStarts == 0);
    assert(pros::adi::valveWrites.empty());

    run({{.r1=true}, {.r1=true}, {}, {.r1=true}});
    expect(0,false);
    expect(1,false); // A button already held on entry is not a new press.
    expect(2,false);
    expect(3,true);
    run({{.r1=true}, {.r1=true}, {}, {.r1=true}}); // No intake latch survives re-entry.
    expect(0,false);
    expect(1,false);
    expect(3,true);

    run({{.enabled=false,.b=true,.r1=true}});
    assert(pros::adi::valveWrites.empty());
    assert(fixture::driveUpdates == 0 && fixture::liftUpdates == 0);

    // Radio loss may report R1 released: reconnecting with R1 down is not a press.
    run({{}, {.r1=true}, {.connected=false}, {.connected=false},
         {.r1=true}, {.r1=true}, {}, {.r1=true}});
    expect(1,true);
    expect(2,false);
    expect(3,false);
    expect(4,false);
    expect(5,false);
    expect(6,false);
    expect(7,true);

    // The linked PROS version returns the raw VEX connection status. Both
    // tethered and radio links must allow immediate full-voltage intake.
    for (int connection : {1, 2}) {
        run({{.connected=connection}, {.connected=connection,.r1=true},
             {.connected=connection,.r1=true}, {.connected=connection},
             {.connected=connection,.r1=true}});
        expect(0,false);
        expect(1,true);
        expect(2,true);
        expect(3,true);
        expect(4,false);
    }
    // Positive error codes must not be mistaken for a healthy link.
    for (int disconnected : {0, 0x7fffffff, -1, 3}) {
        run({{.connected=2}, {.connected=2,.r1=true},
             {.connected=disconnected}, {.connected=2,.r1=true},
             {.connected=2}, {.connected=2,.r1=true}});
        expect(1,true);
        expect(2,false);
        expect(3,false); // Reconnecting while R1 is held cannot restart intake.
        expect(4,false);
        expect(5,true);
    }

    // A held R2 produces a one-second pulse, then stops without retriggering.
    std::vector<fixture::Input> release(115, fixture::Input{.connected=2});
    release[1].r1 = true;
    for (unsigned i=2; i<=110; ++i) release[i].r2 = true;
    release[2].l1 = true;
    release[10].r1 = true;
    run(release);
    expect(1,true);
    for (unsigned i=2; i<=101; ++i) expect(i,false,true);
    for (unsigned i=102; i<release.size(); ++i) expect(i,false);
    assert(fixture::liftUpUpdates == 1);

    run({{}, {.r2=true}, {.r1=true,.r2=true}, {.r1=true}, {}, {.r1=true}});
    expect(1,false,true);
    expect(2,false,true); // A simultaneous R1 does not interrupt the pulse.
    expect(3,false,true); // Release does not stop it.
    expect(5,false,true); // R1 cannot interrupt it.

    run({{.r2=true}, {.r2=true}, {}, {.r2=true}, {.connected=0,.r2=true},
         {.connected=2,.r2=true}, {}, {.r2=true}}, false);
    expect(0,false);
    expect(1,false); // Held on entering driver does not open.
    expect(3,false,true); // Claw is independent of the drivetrain handoff.
    expect(4,false);
    expect(5,false); // Held through a link loss does not resume.
    expect(7,false,true); // Disable at the end of run clears this request.
}

void testLegacyScheduledCommands() {
    // The unused pneumatic route API is preserved independently of active P3.
    robot::subsystems::Claw manualClaw;
    manualClaw.initialize();
    const auto serviceClaw = [&](std::uint32_t now) {
        const bool fired = manualClaw.service(now);
        manualClaw.serviceOutput();
        return fired;
    };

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
}

void testClawCaptureRequestsLiftOnce() {
    std::vector<fixture::Input> capture(45, fixture::Input{.clawCurrentMa=1500});
    capture[1].r1 = true;
    capture[44].r2 = true;
    run(capture, true, 0, 1);
    assert(fixture::carryRequestedAt == 380); // 200 ms after driver observes capture at 180 ms.
    assert(!fixture::homeStarts && !fixture::liftUpUpdates && !fixture::liftDownUpdates);
    assert(fixture::snapshots[16].voltage == 12000);
    assert(fixture::snapshots[17].voltage == 12000);
    assert(fixture::snapshots[19].voltage == 12000);
    assert(fixture::snapshots[37].voltage == 12000);
    assert(fixture::snapshots[44].voltage == -12000);
    auto disabled = capture;
    disabled.resize(37);
    run(disabled);
    auto opening = capture;
    opening[38].r2 = true; // An R2 on the due tick still wins.
    run(opening);
    auto toggledOff = capture;
    toggledOff[38].r1 = true; // The claw service has not applied this driver sample yet.
    run(toggledOff);
    auto manualTakeover = capture;
    manualTakeover[25].l2 = true;
    run(manualTakeover); // Releasing before the deadline does not re-arm the assist.
    // Manual controls win even on the tick that consumes the confirmation.
    capture[18].l1 = true;
    run(capture);
    capture[18].l1 = false;
    capture[18].b = true;
    run(capture, true, 1);
    capture[18].b = false;
    capture[18].r2 = true;
    run(capture);
    capture[18].r2 = false;
    capture[18].connected = 0;
    run(capture);
}

int main() {
    testDriverLoop();
    testClawCaptureRequestsLiftOnce();
    testLegacyScheduledCommands();
    std::puts("Real driver: R1/R2, capture lift, B return, and mode gates: PASS");
}
