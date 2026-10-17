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
    assert(cascade_bringup::returnHomeConfig.targetHeightIn == cascade_bringup::encoderConfig.bottomHeightIn);
    auto config = cascade_bringup::returnHomeConfig;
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
    cascade_manual::Controller motors(cascade_bringup::initialReversals);
    motors.setVoltage(-3000);
    assert((motors.state().commandMv == std::array<int, 3>{3000, 3000, -3000}));
    motors.setVoltage(15000);
    assert((motors.state().commandMv == std::array<int, 3>{-12000, -12000, 12000}));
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
    auto aConfig = cascade_bringup::autonomousHeightConfig; aConfig.targetHeightIn = 20;
    assert(aConfig.raiseMv == 12000 && aConfig.lowerMv == 4800 && aConfig.approachDistanceIn == 0);
    Controller auton(aConfig);
    step(auton, 0, 5, true); // far below: full
    assert(auton.state().commandMv == 12000);
    step(auton, 100, 19); // 1 in below: still full (no crawl zone)
    assert(auton.state().commandMv == 12000);
    step(auton, 200, 19.6); // inside tolerance: done, zero (HOLD keeps it)
    assert(auton.state().phase == Phase::Completed && auton.state().commandMv == 0);
    step(auton, 300, 30, true); // from above: 40% down
    assert(auton.state().commandMv == -4800);
    step(auton, 400, 21); // 1 in above: still 40%
    assert(auton.state().commandMv == -4800);
    step(auton, 500, 20.2);
    assert(auton.state().phase == Phase::Completed && auton.state().commandMv == 0);
    std::puts("Cascade Y home: target, approach, manual/disable, timeout and feedback faults: PASS");
}
