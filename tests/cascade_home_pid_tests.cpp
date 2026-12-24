#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>
#include "subsystems/cascade_config.hpp"

using cascade_home::Phase;
using cascade_home::PidController;
using cascade_home::BottomContact;
cascade_estimation::CascadeState reading(uint32_t now, double height) {
    cascade_estimation::CascadeState result;
    result.timestampMs = now;
    result.heightIn = height;
    result.referenceValid = result.heightValid = result.externalConnected = true;
    return result;
}
template <typename Controller>
void step(Controller& c, uint32_t now, double height, bool request = false,
          bool enabled = true, bool manual = false) {
    c.update(now, enabled, manual, request, reading(now, height));
}

void testDriverLqr() {
    cascade_home::LqrController c(robot::subsystems::cascade_config::returnHomeConfig);
    constexpr double bottom = robot::subsystems::cascade_config::bottomHeightIn, stalled = bottom + 1;
    step(c, 0, bottom, true);
    assert(c.state().phase == Phase::Completed && c.state().commandMv == 0);
    c.cancel(); // Separate scenario: already stationary at 15 in.
    step(c, 10, 15, true);
    assert(c.state().active() && c.state().commandMv == -12000);
    step(c, 20, 7);
    assert(c.state().active() && c.state().commandMv == 0); // Drop speed asks for Hold, not reversal.
    step(c, 30, bottom + 0.3);
    assert(c.state().phase == Phase::Completed && c.state().commandMv == 0);
    step(c, 40, 8);
    assert(c.state().commandMv == 0); // Rebound doesn't resume the move.

    c.cancel(); // A new stationary position for the stall-assist test.
    step(c, 100, stalled, true);
    const int nominal = c.state().commandMv;
    assert(-2000 < nominal && nominal < 0);
    for (uint32_t t = 110; t < 250; t += 10) step(c, t, stalled);
    assert(c.state().commandMv == nominal);
    for (uint32_t t = 250; t <= 1000; t += 10) step(c, t, stalled, true);
    assert(c.state().commandMv < -4500 && c.state().commandMv > -6000);
    const int plateau = c.state().commandMv;
    step(c, 1010, stalled);
    assert(c.state().commandMv == plateau);
    step(c, 5100, stalled); // Repeated requests did not extend the original deadline.
    assert(c.state().phase == Phase::TimedOut && c.state().commandMv == 0);
    step(c, 5110, stalled, true);
    assert(c.state().commandMv == nominal); // No learned assist survives a new run.
    c.update(5220, true, false, false, reading(5110, stalled));
    assert(c.state().phase == Phase::SensorFault && c.state().commandMv == 0);
    step(c, 5230, stalled, true);
    step(c, 5240, stalled, false, false);
    assert(c.state().phase == Phase::Cancelled && c.state().commandMv == 0);
    step(c, 5250, stalled);
    assert(!c.state().active() && c.state().commandMv == 0);
}

void testSwitchTaper() {
    const auto config = robot::subsystems::cascade_config::switchHomeConfig;
    auto downwardRequest = [&](double aboveReference) {
        cascade_home::LqrController c(config);
        c.update(10, true, false, true, reading(10, config.targetHeightIn + aboveReference), BottomContact::Open);
        assert(c.state().active());
        return -c.state().commandMv;
    };
    // The last inches no longer sit at one speed setpoint. A low P6 estimate
    // still allows motion until H closes or a fault cuts power.
    const int higher = downwardRequest(1.0);
    const int closer = downwardRequest(.25);
    const int estimatedLow = downwardRequest(-.8);
    assert(higher > closer && closer > estimatedLow && estimatedLow > 0);
    cascade_home::LqrController c(config);
    const auto low = reading(10, config.targetHeightIn - .8);
    c.update(10, true, false, true, low, BottomContact::Pressed);
    assert(c.state().phase == Phase::Completed && c.state().commandMv == 0);
}

int main() {
    testDriverLqr();
    testSwitchTaper();
    const auto live = robot::subsystems::cascade_config::driverReturnPidBaseline;
    assert(live.descentOnly && live.maxVoltageMv == 12000 && live.coarseVoltageMv == 0);
    PidController y(live);
    step(y, 0, 5, true);
    assert(y.state().phase == Phase::Completed && y.state().commandMv == 0);
    step(y, 10, 30, true);
    assert(y.state().commandMv == -12000);
    step(y, 110, 9);
    assert(y.state().active() && y.state().commandMv == 0); // Fast descent asks for braking, never raising.
    step(y, 120, live.targetHeightIn + 0.3);
    assert(y.state().phase == Phase::Completed && y.state().commandMv == 0);
    step(y, 130, live.targetHeightIn + 1.5, true);
    assert(y.state().commandMv == -1800); // 1.5 in of error, still no voltage floor.
    step(y, 140, 8, true, true, true);
    assert(y.state().phase == Phase::Cancelled && y.state().commandMv == 0);
    step(y, 150, 8);
    assert(y.state().commandMv == 0); // No restart without a fresh press.

    auto config = robot::subsystems::cascade_config::scoringLowerConfig;
    config.coarseVoltageMv = 12000; // Historical fixture for the generic PID arithmetic tests.
    assert(config.targetHeightIn == robot::subsystems::cascade_config::encoderConfig.bottomHeightIn);
    assert(config.maxVoltageMv == 12000 && config.kI == 0 && config.kD > 0);
    assert(config.coarseVoltageMv == 12000 && config.quickMinVoltageMv == 2000);
    assert(config.quickDistanceIn == 5 && config.quickGains.kP == 800 && config.quickGains.kD == 240);
    config.quickDistanceIn = 0; // Single-stage arithmetic regression; handoff has dedicated tests.
    config.coarseVoltageMv = 0;
    config.minVoltageMv = 6000; // Exercise the generic PID floor independently of FULL.
    config.targetHeightIn = 6; // Simple host-test coordinates, not robot calibration.
    PidController floor(config);
    step(floor, 0, 8, true);
    assert(floor.state().commandMv == -6000);
    step(floor, 10, 6.5);
    assert(floor.state().phase == Phase::Completed && floor.state().commandMv == 0);
    PidController opposing(config);
    step(opposing, 0, 10, true);
    step(opposing, 10, 9.1); // Rapid descent makes D request light upward braking.
    assert(opposing.state().commandMv == 830); // Not increased to +6000.
    auto zeroGains = config;
    zeroGains.kP = zeroGains.kI = zeroGains.kD = 0;
    PidController zeroOutput(zeroGains);
    step(zeroOutput, 0, 8, true);
    assert(zeroOutput.state().active() && zeroOutput.state().commandMv == 0);
    for (int exit = 0; exit < 6; ++exit) {
        PidController c(config);
        step(c, 0, 8, true);
        assert(c.state().commandMv == -6000);
        if (exit == 0) step(c, 10, 6.5);
        if (exit == 1) step(c, 10, 5.4);
        if (exit == 2) step(c, config.timeoutMs, 8);
        if (exit == 3) step(c, 10, 8, false, false);
        if (exit == 4) step(c, 10, 8, false, true, true);
        if (exit == 5) {
            auto bad = reading(10, 8); bad.referenceValid = false;
            c.update(10, true, false, false, bad);
        }
        assert(!c.state().active() && c.state().commandMv == 0);
    }
    auto invalidFloor = config;
    invalidFloor.minVoltageMv = 12001;
    PidController badFloor(invalidFloor);
    step(badFloor, 0, 8, true);
    assert(badFloor.state().phase == Phase::SensorFault && badFloor.state().commandMv == 0);
    config.minVoltageMv = 0; // Continue testing the unclamped P/I/D arithmetic independently.
    PidController far(config), near(config);
    step(far, 0, 30, true);
    step(near, 0, 8, true);
    assert(far.state().commandMv == -12000);
    assert(near.state().commandMv == -1400); // Proportional, not the old 3 V crawl.
    step(near, 10, 8);
    assert(near.state().commandMv == -1400);

    // D opposes a descent; no derivative kick on the initial target request.
    PidController damping(config);
    step(damping, 0, 10, true);
    assert(damping.state().commandMv == -2800);
    step(damping, 100, 9.9);
    assert(damping.state().commandMv > -2730); // P alone would command -2730.
    // Measured 1 in/s descent, filter alpha = 100/(50+100).
    assert(damping.state().commandMv == -2597);
    step(damping, 100, 9.9); // Same timestamp: no divide by zero or extra integration.
    assert(damping.state().commandMv == -2597);

    // Stopping, no auto-restart, below-reference correction, first crossing.
    step(near, 20, 6.5);
    assert(near.state().phase == Phase::Completed && near.state().commandMv == 0);
    step(near, 30, 8);
    assert(!near.state().active());
    step(near, 40, 4, true);
    assert(near.state().commandMv == 1400);
    step(near, 50, 6.6);
    assert(near.state().phase == Phase::Overshot && near.state().commandMv == 0);
    step(near, 60, 6, true);
    assert(near.state().phase == Phase::Completed);

    PidController takeover(config);
    step(takeover, 0, 20, true);
    step(takeover, 10, 19, false, true, true);
    assert(takeover.state().phase == Phase::Cancelled && takeover.state().commandMv == 0);
    step(takeover, 20, 20, true, true, true); // Manual wins a simultaneous R1 press.
    step(takeover, 30, 20);
    assert(!takeover.state().active());
    step(takeover, 40, 20, true);
    step(takeover, 50, 20, false, false);
    assert(takeover.state().phase == Phase::Cancelled && takeover.state().commandMv == 0);
    step(takeover, 60, 20);
    assert(!takeover.state().active());

    // Active repeat requests do not reset the deadline; uint32 wrap is valid.
    PidController timeout(config);
    const uint32_t start = 0xffffff00;
    step(timeout, start, 30, true);
    for (uint32_t elapsed = 100; elapsed < config.timeoutMs; elapsed += 100)
        step(timeout, uint32_t(start + elapsed), 30, true);
    step(timeout, uint32_t(start + config.timeoutMs), 30);
    assert(timeout.state().phase == Phase::TimedOut && timeout.state().commandMv == 0);

    for (int fault = 0; fault < 6; ++fault) {
        PidController c(config);
        step(c, 0, 20, true);
        auto f = reading(10, 19);
        if (fault == 0) f.referenceValid = false;
        if (fault == 1) f.heightValid = false;
        if (fault == 2) f.externalConnected = false;
        if (fault == 3) f.heightIn = std::numeric_limits<double>::quiet_NaN();
        if (fault == 4) f.heightIn = std::numeric_limits<double>::infinity();
        if (fault == 5) f.timestampMs = uint32_t(10 - 101);
        c.update(10, true, false, false, f);
        assert(c.state().phase == Phase::SensorFault && c.state().commandMv == 0);
    }
    PidController missedTick(config);
    step(missedTick, 0, 20, true);
    step(missedTick, 101, 19);
    assert(missedTick.state().phase == Phase::SensorFault);
    auto invalidConfig = config;
    invalidConfig.kP = std::numeric_limits<double>::quiet_NaN();
    PidController invalid(invalidConfig);
    step(invalid, 0, 20, true);
    assert(invalid.state().phase == Phase::SensorFault && invalid.state().commandMv == 0);

    // Optional I term: integrates using real seconds, clamps contribution,
    // and does not wind up while P has already saturated the motor output.
    auto integralConfig = config;
    integralConfig.kP = 0; integralConfig.kI = 100; integralConfig.kD = 0;
    integralConfig.integralLimitMv = 100;
    PidController integral(integralConfig);
    step(integral, 0, 8, true);
    step(integral, 100, 8);
    assert(integral.state().commandMv == -20);
    step(integral, 150, 8);
    assert(integral.state().commandMv == -30); // 50 ms, not a fixed tick assumption.
    for (uint32_t t = 250; t <= 950; t += 100) step(integral, t, 8);
    assert(integral.state().commandMv == -100);
    integralConfig.kP = 700;
    PidController antiWindup(integralConfig);
    step(antiWindup, 0, 30, true);
    for (uint32_t t = 100; t <= 1000; t += 100) step(antiWindup, t, 30);
    step(antiWindup, 1100, 8);
    step(antiWindup, 1200, 8);
    assert(antiWindup.state().commandMv == -1440); // Only the two unsaturated ticks integrated.
    std::puts("Cascade Y LQR and PID regressions: boost, damping, limits, faults, takeover: PASS");
}
