// Exercise the real PID and P3/P2 adapter without connected hardware.
#include <cassert>
#include <cmath>
#include "pros/error.h"
#include "pros/rtos.h"
#include "subsystems/claw.hpp"

namespace fixture { inline bool driver = true, autonomous = false; }
namespace robot {
bool driverEnabled() { return fixture::driver; }
bool autonomousEnabled() { return fixture::autonomous; }
class Superstructure {
  public:
    static uint32_t clawRequest(const subsystems::Claw& claw) { return claw.requested_.load(); }
    static bool openIfCurrent(subsystems::Claw& claw, uint32_t request) { return claw.openIfCurrent(request); }
};
}

using robot::subsystems::Claw;
using robot::subsystems::ClawConfig;
using State = Claw::PositionState;
namespace pid = robot::subsystems::claw_pid;
namespace motor = pros::motor_test;
namespace sensor = pros::rotation_test;
constexpr ClawConfig config;

void testPid() {
    assert(config.pid.valid());
    // Use a fixed model-test tune so changing gains for the robot does not
    // change the expected behavior of this synthetic plant.
    const pid::Config model{160, 75, 18, 900, 12, 30, 100, 2500, 50};
    pid::Controller controller(model);
    // Vary friction and inertia, not claims about the physical robot.
    for (const double speedPerVolt : {20., 100., 150.}) {
        for (const auto goal : {pid::Goal{3000, 250, 6000}, pid::Goal{-7000, 500, 6000}}) {
            for (const double start : {70., -70.}) {
                double angle = start, velocity = 0;
                unsigned crossings = 0;
                double prior = goal.targetCdeg / 100. - angle;
                controller.start(0, int(angle * 100), goal);
                bool settled = false;
                for (uint32_t t = 0; t <= model.timeoutMs; t += 10) {
                    const auto result = controller.update(t, int(std::lround(angle * 100)));
                    assert(result.phase != pid::Phase::TimedOut && std::abs(result.voltageMv) <= goal.maxMv);
                    if (result.phase == pid::Phase::Settled) {
                        assert(std::abs(angle * 100 - goal.targetCdeg) <= goal.toleranceCdeg + 0.5);
                        assert(std::abs(velocity) < 14);
                        settled = true;
                        break;
                    }
                    const double volts = result.voltageMv / 1000.;
                    const double friction = speedPerVolt == 20. ? 0.8 : 0.2;
                    const double effective = std::copysign(std::max(0., std::abs(volts) - friction), volts);
                    const double next = velocity + (speedPerVolt * effective - velocity) * (1 - std::exp(-0.01 / 0.08));
                    angle += (velocity + next) * .005;
                    velocity = next;
                    const double error = goal.targetCdeg / 100. - angle;
                    if (prior * error < 0) ++crossings;
                    prior = error;
                }
                assert(settled && crossings <= 2);
            }
        }
    }

    const pid::Goal center{3000, 250, 6000};
    controller.start(0, 3000, center);
    assert(controller.update(0, 3000).phase == pid::Phase::Settling);
    assert(controller.update(150, 3000).phase == pid::Phase::Settling); // Stale gap restarts the dwell.
    for (uint32_t t = 160; t < 250; t += 10)
        assert(controller.update(t, 3000).phase == pid::Phase::Settling);
    assert(controller.update(250, 3000).phase == pid::Phase::Settled);

    // Integral builds smoothly when restrained near target, but cannot wind up at the ceiling.
    controller.start(0, 1000, {7000, 0, 3000});
    for (uint32_t t = 0; t <= 1000; t += 10)
        assert(controller.update(t, 1000).voltageMv == 3000);
    const auto recovered = controller.update(1100, 6900); // Long gap clears velocity, not the request.
    assert(recovered.phase == pid::Phase::Seeking && recovered.voltageMv == 160);
    assert(controller.update(1120, 6900).voltageMv > 160);
}

int initialPidVoltage(int target, int angle) {
    return int(std::lround(std::clamp(config.pid.kp * (target - angle) / 100,
                                     -float(config.maxTravelMv), float(config.maxTravelMv))));
}

void powered(const Claw& claw, State state, int mv) {
    assert(claw.positionState() == state && motor::voltage() == mv);
    assert(!motor::commands.back().calledBrake);
    assert(motor::brakeWrites.back().mode == pros::MotorBrake::hold);
}

void stopped(const Claw& claw, State state) {
    assert(claw.positionState() == state && motor::voltage() == 0);
    assert(motor::commands.back().calledBrake);
    assert(motor::brakeWrites.back().mode == pros::MotorBrake::hold);
}

void testSkillsGrip() {
    fixture::driver = false;
    fixture::autonomous = true;
    const int limit = config.closeCurrentLimitMa;
    const auto tick = [&](Claw& claw, int current, int voltsMv) {
        motor::currentMa = current;
        pros::c::nowMs += 10;
        claw.service();
        powered(claw, State::Closing, voltsMv);
    };
    Claw claw;
    claw.initialize();
    assert(claw.close({.fullVoltage = true}));
    tick(claw, limit - 1, config.closeVoltageMv);
    assert(claw.closeTripToken() == 0);
    tick(claw, PROS_ERR, config.closeVoltageMv); // No voltage change or false trip on a missing reading.
    assert(claw.closeTripToken() == 0);
    tick(claw, limit, config.closeVoltageMv); // 1 A signals the lift without changing the grip.
    const auto trip = claw.closeTripToken();
    assert(trip != 0);
    tick(claw, limit - 1, config.closeVoltageMv);
    tick(claw, PROS_ERR, config.closeVoltageMv);
    tick(claw, limit + 1, config.closeVoltageMv);
    assert(claw.closeTripToken() == trip);

    assert(claw.close({.liftAssist = false, .fullVoltage = true}));
    assert(claw.closeTripToken() == 0); // A new close does not reuse its predecessor's trip.
    tick(claw, limit, config.closeVoltageMv);
    assert(claw.closeTripToken() == 0); // The voltage option is independent of lift assist.
    fixture::autonomous = false;
    claw.service();
    stopped(claw, State::Idle);
    fixture::autonomous = true;
    claw.service();
    stopped(claw, State::Idle); // No resume after disable.
    assert(claw.close());
    tick(claw, limit - 1, config.closeVoltageMv);
    tick(claw, PROS_ERR, config.limitedCloseVoltageMv);
    assert(claw.closeTripToken() == 0);
    tick(claw, limit, config.limitedCloseVoltageMv); // Normal auton grip is unchanged.
    assert(claw.closeTripToken() != 0);
    claw.stop();
    claw.service();
    stopped(claw, State::Idle);
}

int main() {
    testPid();
    Claw claw;
    sensor::angle = 29100; // No tare or assumed starting angle.
    assert(motor::constructions.empty() && sensor::port == 0);
    claw.initialize();
    claw.service();
    assert(sensor::port == 2 && claw.angleCdeg() == 29100);
    stopped(claw, State::Idle);
    auto driver = [&](int angle, bool r1 = false, bool r2 = false, bool online = true,
                      bool bottomContact = false, unsigned ms = 10) {
        sensor::angle = angle;
        pros::c::nowMs += ms;
        claw.updateDriverInput(online, r1, r2);
        claw.service(bottomContact);
    };
    auto settle = [&](int angle, State state, bool r2 = false) {
        for (int i = 0; i < 45 && claw.positionState() != state; ++i) driver(angle, false, r2);
        stopped(claw, state);
    };
    claw.beginDriverControl(true, false);
    constexpr int match = config.matchloadAngleCdeg;
    constexpr int closeMv = config.closeVoltageMv;
    constexpr int limitedMv = config.limitedCloseVoltageMv;
    constexpr int threshold = config.closeCurrentLimitMa;
    driver(29100, true); stopped(claw, State::Idle); // Held at entry.
    driver(29100);
    driver(29100, true); powered(claw, State::Closing, closeMv);
    motor::currentMa = PROS_ERR;
    driver(4500, false, false, true, false, 100);
    powered(claw, State::Closing, closeMv); // No false trip or voltage change if current feedback is unavailable.
    assert(claw.closeTripToken() == 0);
    motor::currentMa = threshold;
    driver(4500, false, false, true, false, 120000);
    powered(claw, State::Closing, closeMv); // A trip doesn't reduce driver voltage or time out the close.
    const auto trip = claw.closeTripToken();
    assert(trip != 0);
    motor::currentMa = threshold + 1;
    driver(4500); powered(claw, State::Closing, closeMv);
    motor::currentMa = threshold - 1;
    driver(4500); powered(claw, State::Closing, closeMv);
    assert(claw.closeTripToken() == trip); // Current changes don't retrigger the lift on the same close.
    motor::currentMa = threshold + 1;
    for (int angle : {6999, 7000, 9000, 10000, PROS_ERR}) {
        driver(angle); powered(claw, State::Closing, closeMv); // No angle-dependent close exit.
        assert(claw.closeTripToken() == trip);
    }

    // The high-current reading carries through this move without changing the matchload PID output.
    driver(4500, true); powered(claw, State::Centering, initialPidVoltage(match, 4500));
    driver(34500);
    assert(claw.positionState() == State::Centering && motor::voltage() > 0); // Correct through zero.
    driver(match);
    assert(claw.positionState() != State::CenterHold); // Passing through angle at speed isn't success.
    settle(match, State::CenterHold);
    motor::currentMa = 0;
    driver(match, true); powered(claw, State::Closing, closeMv);
    driver(4500); // No new claw target until a bottom contact is delivered.
    assert(claw.positionState() == State::Closing);
    driver(4500, false, false, true, true); powered(claw, State::Centering, initialPidVoltage(match, 4500));
    settle(match, State::CenterHold);
    motor::currentMa = threshold + 1;
    driver(match, false, true, true, true);
    powered(claw, State::Opening, initialPidVoltage(config.openAngleCdeg, match)); // R2 wins; no current gate.
    settle(29000, State::OpenHold, true);
    driver(29000, false, true); stopped(claw, State::OpenHold); // Held button doesn't restart.
    driver(29000, false, false, true, true); // B from open with the lift already down.
    powered(claw, State::Centering, initialPidVoltage(match, -7000));
    settle(match, State::CenterHold);
    const auto heldWrites = motor::commands.size();
    driver(match, false, false, true, true);
    stopped(claw, State::CenterHold);
    assert(motor::commands.size() == heldWrites); // No restart or toggle while in-band.
    const int drifted = match + config.matchloadToleranceCdeg + 150;
    driver(drifted, false, false, true, true); // A fresh B press can recover from drift.
    powered(claw, State::Centering, initialPidVoltage(match, drifted));
    settle(match, State::CenterHold);
    motor::currentMa = 0;
    driver(match, true); powered(claw, State::Closing, closeMv);

    driver(4000, false, false, true, true); powered(claw, State::Centering, initialPidVoltage(match, 4000));
    driver(4000, false, false, true, false, config.pid.timeoutMs);
    stopped(claw, State::Timeout);
    driver(match); stopped(claw, State::Timeout); // Faulted request never replays.
    driver(match, true); powered(claw, State::Closing, closeMv);
    pros::c::nowMs += 51;
    claw.service(true); stopped(claw, State::Idle); // Stale driver frame, even if B trips.
    driver(match, true); stopped(claw, State::Idle);
    driver(match);
    driver(match, true); powered(claw, State::Closing, closeMv);
    driver(match, false, false, false); stopped(claw, State::Idle);
    driver(match, true); stopped(claw, State::Idle);

    assert(!claw.close() && !claw.open() && !claw.matchload());
    fixture::driver = false;
    fixture::autonomous = true;
    sensor::angle = 0;
    assert(claw.close({.liftAssist = false})); // Same voltage gate, no lift request.
    claw.service(true); powered(claw, State::Closing, closeMv); // Driver B cannot affect autonomous.
    motor::currentMa = threshold;
    claw.service(); powered(claw, State::Closing, limitedMv);
    assert(claw.closeTripToken() == 0);
    motor::currentMa = threshold - 1;
    claw.service(); powered(claw, State::Closing, closeMv);
    const auto earlierClose = robot::Superstructure::clawRequest(claw);
    assert(claw.close({.liftAssist = false}));
    assert(!robot::Superstructure::openIfCurrent(claw, earlierClose)); // A new grip supersedes the armed open.
    const auto currentClose = robot::Superstructure::clawRequest(claw);
    assert(robot::Superstructure::openIfCurrent(claw, currentClose));
    claw.service(); powered(claw, State::Opening, initialPidVoltage(config.openAngleCdeg, 0));
    fixture::autonomous = false;
    claw.service(); stopped(claw, State::Idle);
    fixture::autonomous = true;
    sensor::angle = 500;
    assert(claw.close());
    claw.service(); powered(claw, State::Closing, closeMv);
    motor::currentMa = threshold;
    claw.service(); powered(claw, State::Closing, limitedMv);
    assert(claw.closeTripToken() != 0 && claw.closeTripToken() != trip);
    assert(claw.matchload());
    assert(claw.closeTripToken() == 0); // Replaces the close before the next output tick.
    sensor::angle = (match + 1500 + 36000) % 36000;
    claw.service(); powered(claw, State::Centering, initialPidVoltage(match, match + 1500));
    sensor::angle = (match + 36000) % 36000;
    for (int i = 0; i < 45 && claw.positionState() != State::CenterHold; ++i) {
        pros::c::nowMs += 10;
        claw.service();
    }
    stopped(claw, State::CenterHold);
    assert(claw.closeTripToken() == 0);
    sensor::angle = PROS_ERR;
    claw.service(); stopped(claw, State::SensorFault);
    assert(claw.closeTripToken() == 0);
    assert(claw.angleCdeg() == Claw::invalidAngleCdeg);
    sensor::angle = 500;
    claw.service(); stopped(claw, State::SensorFault);
    sensor::installed = false;
    assert(!claw.open() && !claw.matchload());
    assert(claw.close({.liftAssist = false}));
    claw.service(); powered(claw, State::Closing, limitedMv); // P2 is only required for position moves.
    motor::installed = false;
    const auto beforeDisconnect = motor::commands.size();
    claw.service();
    assert(claw.positionState() == State::MotorFault && motor::commands.size() == beforeDisconnect);
    motor::installed = true;
    claw.service(); stopped(claw, State::MotorFault); // Reassert HOLD, never resume a faulted request.
    sensor::installed = true;
    claw.stop();
    claw.service(); stopped(claw, State::Idle);
    for (const auto& write : motor::commands) assert(write.port == -3 && write.rpm == 0);
    for (const auto& write : motor::brakeWrites) assert(write.mode == pros::MotorBrake::hold);
    testSkillsGrip();
}
