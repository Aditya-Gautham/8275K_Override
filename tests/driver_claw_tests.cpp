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
    int clawAngleCdeg = robot::subsystems::RatchetClawConfig{}.matchloadAngleCdeg;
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
inline unsigned liftRequestedAt = 0;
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
    ++fixture::captureLiftRequests;
    fixture::liftRequestedAt = pros::millis();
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
    pros::rotation_test::angle = current().clawAngleCdeg;
    ratchetClaw.service(); // The persistent output task consumes this driver sample.
    snapshots.push_back({ratchetClaw.closing(), pros::motor_test::voltage(), pros::motor_test::velocity(),
                         hWrites()});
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
    fixture::liftRequestedAt = 0;
    pros::adi::valveWrites.clear();
    pros::motor_test::commands.clear();
    opcontrol();
    // Compare drive/lift inputs; the physical claw additionally requires P2 feedback.
    driver_controls::Controller simulated;
    unsigned homes = 0, raises = 0, lowers = 0;
    for (unsigned i = 0; i < fixture::snapshots.size(); ++i) {
        const auto& input = fixture::inputs[i];
        const bool linked = input.connected == 1 || input.connected == 2;
        const auto intent = simulated.update({linked, input.throttle, input.steer,
                                              input.l1, input.l2, input.b, input.r1, input.r2});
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
    assert(!ratchetClaw.closing() && pros::motor_test::voltage() == 0);
    for (const auto& write : pros::motor_test::commands) {
        assert(write.port == -3);
        constexpr robot::subsystems::RatchetClawConfig config;
        assert(write.voltage == config.closeVoltageMv || std::abs(write.voltage) <= config.maxTravelMv);
        assert(write.rpm == 0);
        assert(!write.calledBrake || write.voltage == 0);
    }
    assert(pros::adi::valveWrites.empty()); // Neither H nor G may actuate in driver.
    assert(fixture::homeStarts == expectedHomeStarts);
    assert(fixture::captureLiftRequests == expectedCaptureLiftRequests);
}
void expect(unsigned index, bool intaking, bool opening = false) {
    assert(index < fixture::snapshots.size());
    assert(fixture::snapshots[index].intaking == intaking);
    constexpr robot::subsystems::RatchetClawConfig config;
    const int mv = fixture::snapshots[index].voltage;
    if (opening) assert(mv < 0 && mv >= -config.maxTravelMv);
    else if (intaking) {
        const int current = fixture::inputs[index].clawCurrentMa;
        const bool belowLimit = current >= 0 && current < config.closeCurrentLimitMa;
        assert(mv == (belowLimit ? config.closeVoltageMv : config.limitedCloseVoltageMv));
    } else assert(mv == 0);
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
    expect(3,true); // Releasing R1 keeps the close request active.
    expect(4,false); // Second R1 selects matchload, already at its target in this fixture.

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
    // tethered and radio links must allow immediate intake.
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

    // A held R2 stops after the angle settles, not a fixed one-second pulse.
    std::vector<fixture::Input> release(115, fixture::Input{.connected=2});
    release[1].r1 = true;
    for (unsigned i=2; i<=110; ++i) release[i].r2 = true;
    release[2].l1 = true;
    for (unsigned i=10; i<release.size(); ++i) release[i].clawAngleCdeg = 29000;
    run(release);
    expect(1,true);
    for (unsigned i=2; i<10; ++i) expect(i,false,true);
    for (unsigned i=45; i<release.size(); ++i) expect(i,false);
    assert(fixture::liftUpUpdates == 1);

    run({{}, {.r2=true}, {.r1=true,.r2=true}, {.r1=true}, {}, {.r1=true}});
    expect(1,false,true);
    expect(2,true); // A new R1 request can replace an open move.
    expect(3,true); // Release does not stop the new close request.
    expect(5,false); // Return to matchload when already in its band.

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

void testTripRaisesLiftOnce() {
    std::vector<fixture::Input> capture(310, fixture::Input{.clawCurrentMa=2200, .clawAngleCdeg=4500});
    capture[1].r1 = true;
    capture[20].clawCurrentMa = 999;
    capture[21].clawCurrentMa = 1000;
    capture.back().r2 = true;
    run(capture, true, 0, 1);
    assert(fixture::liftRequestedAt == 220); // First trip observed at 20 ms, then 200 ms.
    assert(!fixture::homeStarts && !fixture::liftUpUpdates && !fixture::liftDownUpdates);
    for (unsigned i = 1; i < capture.size() - 1; ++i)
        expect(i, true);
    expect(capture.size() - 1, false, true);
    auto lower = capture;
    lower[12].l2 = true;
    run(lower); // Manual lift cancels the pending raise.
    auto open = capture;
    open[12].r2 = true;
    run(open);
    auto home = capture;
    home[12].b = true;
    run(home, true, 1);
    auto missing = capture;
    for (auto& sample : missing) sample.clawCurrentMa = -1;
    run(missing); // A missing current reading never requests a raise.
}

int main() {
    testDriverLoop();
    testTripRaisesLiftOnce();
    testLegacyScheduledCommands();
    std::puts("Real driver: R1/R2, one lift raise per trip, B return, and mode gates: PASS");
}
