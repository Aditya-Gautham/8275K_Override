#include <cassert>
#include <cstdio>
#include <limits>
#include "subsystems/cascade_config.hpp"
#include "cascade/manual_control.hpp"

using cascade_home::Controller;
using cascade_home::Phase;
cascade_estimation::CascadeState reading(uint32_t now, double height) {
    cascade_estimation::CascadeState s;
    s.timestampMs = now;
    s.heightIn = height;
    s.referenceValid = s.heightValid = s.externalConnected = true;
    return s;
}
void step(Controller& c, uint32_t now, double height, bool request = false,
          bool enabled = true, bool manual = false) {
    c.update(now, enabled, manual, request, reading(now, height));
}
int main() {
    // The robot's home target is the measured bottom height; the controller
    // logic below is exercised at the historical 6 in target so the step
    // table reads the same as when it was written.
    assert(robot::subsystems::cascade_config::returnHomeConfig.targetHeightIn == robot::subsystems::cascade_config::encoderConfig.bottomHeightIn);
    cascade_home::Config config; // Legacy fixed-speed controller remains autonomous-only.
    config.targetHeightIn = 6;
    assert(config.toleranceIn == 0.5 && config.approachDistanceIn == 3);
    Controller c(config);
    step(c, 0, 30, true);
    assert(c.state().active() && c.state().commandMv == -12000);
    step(c, 100, 9);
    assert(c.state().commandMv == -3000);
    step(c, 200, 6.51);
    assert(c.state().active() && c.state().commandMv == -3000);
    step(c, 300, 6.5);
    assert(c.state().phase == Phase::Completed && c.state().commandMv == 0);
    step(c, 400, 7);
    assert(!c.state().active()); // no hunting/restart without a new press
    step(c, 500, 6, true);
    assert(c.state().phase == Phase::Completed && c.state().commandMv == 0);
    step(c, 600, 4, true);
    assert(c.state().commandMv == 3000); // signed debug height below target raises
    step(c, 700, 5.5);
    assert(c.state().phase == Phase::Completed);
    step(c, 800, 30, true);
    step(c, 900, 5.4);
    assert(c.state().phase == Phase::Overshot && c.state().commandMv == 0);

    step(c, 1000, 30, true);
    step(c, 2000, 29, true); // repeated request cannot reset the deadline
    step(c, 11000, 28);
    assert(c.state().phase == Phase::TimedOut && c.state().commandMv == 0);
    step(c, 12000, 20, true);
    step(c, 12010, 20, false, true, true);
    assert(c.state().phase == Phase::Cancelled && c.state().commandMv == 0);
    step(c, 12020, 20, true, true, true); // manual wins simultaneous Y
    step(c, 12030, 20);
    assert(!c.state().active());
    step(c, 13000, 20, true);
    step(c, 13010, 20, false, false);
    assert(c.state().phase == Phase::Cancelled && c.state().commandMv == 0);
    step(c, 13020, 20);
    assert(!c.state().active()); // enable does not resume

    for (int fault = 0; fault < 5; ++fault) {
        step(c, 14000, 20, true);
        auto f = reading(14010, 19);
        if (fault == 0) f.referenceValid = false;
        if (fault == 1) f.heightValid = false;
        if (fault == 2) f.externalConnected = false;
        if (fault == 3) f.heightIn = std::numeric_limits<double>::quiet_NaN();
        if (fault == 4) f.timestampMs = 13900;
        c.update(14010, true, false, false, f);
        assert(c.state().phase == Phase::SensorFault && c.state().commandMv == 0);
    }
    auto invalid = reading(15000, 20);
    invalid.heightValid = false;
    c.update(15000, true, false, true, invalid);
    assert(c.state().phase == Phase::SensorFault && !c.state().active());

    Controller rollover(config);
    const uint32_t start = 0xffffff00;
    step(rollover, start, 20, true);
    step(rollover, uint32_t(start + config.timeoutMs), 20);
    assert(rollover.state().phase == Phase::TimedOut);
    cascade_manual::Controller motors(robot::subsystems::cascade_config::initialReversals);
    motors.setVoltage(-3000);
    assert((motors.state().commandMv == std::array<int, 3>{-3000, 3000, 3000}));
    motors.setVoltage(15000);
    assert((motors.state().commandMv == std::array<int, 3>{12000, -12000, -12000}));
    motors.stop();
    assert((motors.state().commandMv == std::array<int, 3>{0, 0, 0}));

    // The autonomous height request reuses this controller, not a new scale/PID.
    auto liftConfig = config; liftConfig.targetHeightIn = 10;
    Controller lift(liftConfig);
    step(lift, 0, 6, true);
    assert(lift.state().commandMv == 12000);
    step(lift, 100, 7);
    assert(lift.state().commandMv == 3000);
    step(lift, 200, 9.5);
    assert(lift.state().phase == Phase::Completed && lift.state().commandMv == 0);
    step(lift, 300, 15, true);
    assert(lift.state().commandMv == -12000);
    step(lift, 400, 10.5);
    assert(lift.state().phase == Phase::Completed);
    step(lift, 500, 6, true);
    step(lift, 600, 10.6);
    assert(lift.state().phase == Phase::Overshot && lift.state().commandMv == 0);
    step(lift, 700, 6, true);
    auto bad = reading(710, 6); bad.referenceValid = false;
    lift.update(710, true, false, false, bad);
    assert(lift.state().phase == Phase::SensorFault && lift.state().commandMv == 0);
    step(lift, 800, 6, true);
    step(lift, 810, 6, false, false);
    assert(lift.state().phase == Phase::Cancelled && lift.state().commandMv == 0);
    step(lift, 900, 6, true);
    step(lift, 10900, 6);
    assert(lift.state().phase == Phase::TimedOut && lift.state().commandMv == 0);
    // Autonomous mode: raise at 100%, lower at 40%, no approach crawl.
    auto aConfig = robot::subsystems::cascade_config::autonomousHeightConfig; aConfig.targetHeightIn = 20;
    assert(aConfig.raiseMv == 8400 && aConfig.lowerMv == 1800 && aConfig.approachDistanceIn == 0);
    Controller auton(aConfig);
    step(auton, 0, 5, true); // far below: 70%
    assert(auton.state().commandMv == 8400);
    step(auton, 100, 19); // 1 in below: still 70% (no crawl zone)
    assert(auton.state().commandMv == 8400);
    step(auton, 200, 19.6); // inside tolerance: done, zero (HOLD keeps it)
    assert(auton.state().phase == Phase::Completed && auton.state().commandMv == 0);
    step(auton, 300, 30, true); // from above: 15% down
    assert(auton.state().commandMv == -1800);
    step(auton, 400, 21); // 1 in above: still 15%
    assert(auton.state().commandMv == -1800);
    step(auton, 500, 20.2);
    assert(auton.state().phase == Phase::Completed && auton.state().commandMv == 0);
    // Per-move magnitude limits affect both directions, not stopping criteria.
    auto limitedConfig = aConfig;
    limitedConfig.minVoltageMv = 2000; limitedConfig.maxVoltageMv = 6000;
    Controller limited(limitedConfig);
    step(limited, 0, 5, true);
    assert(limited.state().commandMv == 6000);
    step(limited, 10, 19.6);
    assert(limited.state().phase == Phase::Completed && limited.state().commandMv == 0);
    step(limited, 20, 30, true);
    assert(limited.state().commandMv == -2000);
    step(limited, 30, 20.2);
    assert(limited.state().phase == Phase::Completed && limited.state().commandMv == 0);
    auto constantConfig = limitedConfig;
    constantConfig.minVoltageMv = constantConfig.maxVoltageMv = 3000;
    Controller constant(constantConfig);
    step(constant, 0, 5, true);
    assert(constant.state().commandMv == 3000);
    constant.cancel();
    step(constant, 10, 30, true);
    assert(constant.state().commandMv == -3000);
    auto zeroConfig = aConfig;
    zeroConfig.maxVoltageMv = 0;
    Controller zero(zeroConfig);
    step(zero, 0, 5, true);
    assert(zero.state().active() && zero.state().commandMv == 0);
    step(zero, 10000, 5);
    assert(zero.state().phase == Phase::TimedOut && zero.state().commandMv == 0);

    // A positive minimum must never override any exit's zero output.
    for (int exit = 0; exit < 6; ++exit) {
        Controller c(limitedConfig);
        step(c, 0, 5, true);
        assert(c.state().commandMv == 6000);
        if (exit == 0) step(c, 10, 19.6); // tolerance
        if (exit == 1) step(c, 10, 21); // crossing
        if (exit == 2) step(c, 10000, 5); // timeout
        if (exit == 3) step(c, 10, 5, false, false); // disable
        if (exit == 4) step(c, 10, 5, false, true, true); // manual cancel
        if (exit == 5) {
            auto bad = reading(10, 5); bad.referenceValid = false;
            c.update(10, true, false, false, bad);
        }
        assert(!c.state().active() && c.state().commandMv == 0);
        step(c, 10010, 5, true); // subsequent request works without a program reset
        assert(c.state().active() && c.state().commandMv == 6000);
        c.cancel();
        assert(c.state().commandMv == 0);
    }
    auto invalidLimits = aConfig;
    invalidLimits.minVoltageMv = 7000; invalidLimits.maxVoltageMv = 6000;
    Controller invalidBounds(invalidLimits);
    step(invalidBounds, 0, 5, true);
    assert(invalidBounds.state().phase == Phase::SensorFault && invalidBounds.state().commandMv == 0);
    std::puts("Cascade fixed-voltage height controller: limits, exits, manual/disable, timeout and faults: PASS");
}
