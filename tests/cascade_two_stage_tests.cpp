#include <cassert>
#include <cstdio>
#include <limits>
#include "subsystems/cascade_config.hpp"

using namespace cascade_home;
cascade_estimation::CascadeState reading(uint32_t now, double height) {
    cascade_estimation::CascadeState result;
    result.timestampMs = now;
    result.heightIn = height;
    result.referenceValid = result.heightValid = result.externalConnected = true;
    return result;
}
void step(PidController& c, uint32_t now, double height, bool request = false,
          bool enabled = true, bool manual = false) {
    c.update(now, enabled, manual, request, reading(now, height));
}
int main() {
    auto config = robot::subsystems::cascade_config::scoringLowerConfig;
    config.coarseVoltageMv = 12000; // Historic two-stage test fixture; driver Y uses one stage.
    assert(config.quickDistanceIn == 5);
    assert(config.kP == 700 && config.kI == 0 && config.kD == 200);
    assert(config.quickGains.kP == 800 && config.quickGains.kI == 0 && config.quickGains.kD == 240);
    assert(config.coarseVoltageMv == 12000 && config.quickMinVoltageMv == 2000 && config.maxVoltageMv == 12000);
    // Scoring keeps its separate 6 V coarse descent.
    auto scoring = robot::subsystems::cascade_config::scoringLowerConfig;
    assert(scoring.coarseVoltageMv == 6000 && scoring.quickDistanceIn == 5);
    assert(scoring.quickMinVoltageMv == 2000);
    assert(scoring.quickGains.kP == config.quickGains.kP &&
           scoring.quickGains.kI == config.quickGains.kI &&
           scoring.quickGains.kD == config.quickGains.kD);
    scoring.targetHeightIn = 6; // Exactly representable coordinates for the boundary.
    PidController scoringHandoff(scoring);
    step(scoringHandoff, 0, 20, true);
    assert(scoringHandoff.stage() == PidStage::Coarse && scoringHandoff.state().commandMv == -6000);
    step(scoringHandoff, 100, 11.1);
    assert(scoringHandoff.stage() == PidStage::Coarse && scoringHandoff.state().commandMv == -6000);
    step(scoringHandoff, 200, 11);
    assert(scoringHandoff.stage() == PidStage::Quick);
    PidController scoringFloor(scoring);
    step(scoringFloor, 0, 6.7, true);
    assert(scoringFloor.state().commandMv == -2000);
    step(scoringFloor, 10, 6.4);
    assert(scoringFloor.state().phase == Phase::Completed && scoringFloor.state().commandMv == 0);
    auto boundaryConfig = config;
    boundaryConfig.targetHeightIn = 6; // Exact host-test coordinates for the live 5-inch threshold.
    PidController fiveInchHandoff(boundaryConfig);
    step(fiveInchHandoff, 0, 11.1, true);
    assert(fiveInchHandoff.stage() == PidStage::Coarse && fiveInchHandoff.state().commandMv == -12000);
    step(fiveInchHandoff, 100, 11);
    assert(fiveInchHandoff.stage() == PidStage::Quick && fiveInchHandoff.state().commandMv == -3840);
    step(fiveInchHandoff, 200, 11.1);
    assert(fiveInchHandoff.stage() == PidStage::Quick); // No switch back outside five inches.
    PidController directFive(boundaryConfig);
    step(directFive, 0, 11, true);
    assert(directFive.stage() == PidStage::Quick && directFive.state().commandMv == -4000);
    // Keep the following generic arithmetic regressions at their synthetic two-inch threshold.
    // The actual robot configuration and its five-inch boundary are checked above.
    config.quickDistanceIn = 2;
    PidController quickFloor(config);
    step(quickFloor, 0, config.targetHeightIn + 2, true);
    assert(quickFloor.stage() == PidStage::Quick && quickFloor.state().commandMv == -2000);
    step(quickFloor, 10, config.targetHeightIn + 0.4);
    assert(quickFloor.state().phase == Phase::Completed && quickFloor.state().commandMv == 0);
    config.targetHeightIn = 6; // Test coordinates, not a calibration change.
    PidController full(config);
    step(full, 0, 12, true);
    assert(full.state().commandMv == -12000);
    step(full, 100, 10);
    assert(full.stage() == PidStage::Coarse && full.state().commandMv == -12000);
    step(full, 110, 10.5); // Opposing velocity cannot make a far PID reverse the command.
    assert(full.state().commandMv == -12000);
    PidController belowFar(config);
    step(belowFar, 0, 0, true);
    assert(belowFar.state().commandMv == 12000); // Direction still targets final height, not blind descent.
    auto fullVelocityConfig = config;
    fullVelocityConfig.quickMinVoltageMv = 0;
    PidController fullVelocity(fullVelocityConfig);
    step(fullVelocity, 0, 8.5, true);
    assert(fullVelocity.state().commandMv == -12000);
    step(fullVelocity, 100, 8);
    assert(fullVelocity.stage() == PidStage::Quick && fullVelocity.state().commandMv == -800);
    PidController floorHandoff(config);
    step(floorHandoff, 0, 8.1, true);
    assert(floorHandoff.stage() == PidStage::Coarse && floorHandoff.state().commandMv == -12000);
    step(floorHandoff, 100, 8);
    assert(floorHandoff.stage() == PidStage::Quick && floorHandoff.state().commandMv == -2000);
    config.coarseVoltageMv = 0; // Keep regression coverage for generic optional coarse PID math.
    step(floorHandoff, 200, 8.1);
    assert(floorHandoff.stage() == PidStage::Quick && floorHandoff.state().commandMv == -2000);
    config.minVoltageMv = 0; // Inspect actual gain/velocity math without a floor.
    config.quickMinVoltageMv = 0;

    PidController handoff(config);
    step(handoff, 0, 8.5, true); // 2.5 inches left: original gains, same final target.
    assert(handoff.stage() == PidStage::Coarse && handoff.state().commandMv == -1750);
    step(handoff, 100, 8); // Exactly two inches: switch continuously.
    assert(handoff.stage() == PidStage::Quick && handoff.state().active());
    // Preserve filtered velocity -3.3333 in/s: -800*2 - 240*(-3.3333) = -800 mV.
    // Resetting the velocity at handoff would instead produce -1600 mV.
    assert(handoff.state().commandMv == -800);
    step(handoff, 110, 8.1); // Noisy height moves back outside threshold.
    assert(handoff.stage() == PidStage::Quick && handoff.state().commandMv == -1413);
    handoff.cancel();
    step(handoff, 120, 8.5, true);
    assert(handoff.stage() == PidStage::Coarse && handoff.state().commandMv == -1750);

    for (double start : {8.0, 7.5, 7.0}) {
        PidController shortMove(config);
        step(shortMove, 0, start, true);
        assert(shortMove.stage() == PidStage::Quick && shortMove.state().active());
        assert(shortMove.state().commandMv == -int(800 * (start - 6)));
    }
    PidController below(config);
    step(below, 0, 4, true);
    assert(below.stage() == PidStage::Quick && below.state().commandMv == 1600);
    auto single = config;
    single.quickDistanceIn = 0;
    PidController old(single);
    step(old, 0, 10, true);
    assert(old.stage() == PidStage::Coarse && old.state().commandMv == -2800);

    // Crossing into QUICK does not restart the original shared timeout.
    auto deadlineConfig = config;
    deadlineConfig.coarseVoltageMv = 12000;
    PidController deadline(deadlineConfig);
    step(deadline, 0, 12, true);
    for (uint32_t t = 100; t < 9900; t += 100) step(deadline, t, 12, true);
    step(deadline, 9900, 8);
    assert(deadline.stage() == PidStage::Quick && deadline.state().active());
    step(deadline, 10000, 7.9);
    assert(deadline.state().phase == Phase::TimedOut && deadline.state().commandMv == 0);

    // Integral accumulated by COARSE is not carried into QUICK.
    auto integralConfig = config;
    integralConfig.kP = integralConfig.kD = 0;
    integralConfig.kI = 100;
    integralConfig.quickGains = {0, 100, 0};
    PidController integral(integralConfig);
    step(integral, 0, 12, true);
    step(integral, 100, 12);
    assert(integral.state().commandMv == -60);
    step(integral, 200, 8);
    assert(integral.stage() == PidStage::Quick && integral.state().commandMv == -20);

    // Both stages preserve all exits and a fresh request can run afterward.
    auto stopConfig = config;
    stopConfig.coarseVoltageMv = 12000; stopConfig.quickMinVoltageMv = 2000;
    for (double start : {12.0, 8.0}) {
        for (int exit = 0; exit < 6; ++exit) {
            PidController c(stopConfig);
            step(c, 0, start, true);
            assert(c.stage() == (start == 12 ? PidStage::Coarse : PidStage::Quick));
            assert(c.state().commandMv == (start == 12 ? -12000 : -2000));
            if (exit == 0) step(c, 10, 6.5);
            if (exit == 1) step(c, 10, 5.4);
            if (exit == 2) step(c, config.timeoutMs, start);
            if (exit == 3) step(c, 10, start, false, false);
            if (exit == 4) step(c, 10, start, false, true, true);
            if (exit == 5) {
                auto bad = reading(10, start); bad.referenceValid = false;
                c.update(10, true, false, false, bad);
            }
            assert(!c.state().active() && c.state().commandMv == 0);
            step(c, 10010, 8, true);
            assert(c.state().active() && c.stage() == PidStage::Quick);
        }
    }
    auto inheritedFloor = config;
    inheritedFloor.minVoltageMv = 3000; inheritedFloor.quickMinVoltageMv = -1;
    PidController inherited(inheritedFloor);
    step(inherited, 0, 7, true);
    assert(inherited.stage() == PidStage::Quick && inherited.state().commandMv == -3000);
    for (int invalid = 0; invalid < 7; ++invalid) {
        auto bad = config;
        if (invalid == 0) bad.quickDistanceIn = -1;
        if (invalid == 1) bad.quickGains.kD = std::numeric_limits<double>::quiet_NaN();
        if (invalid == 2) bad.quickGains.kP = -1;
        if (invalid == 3) bad.quickMinVoltageMv = -2;
        if (invalid == 4) bad.quickMinVoltageMv = bad.maxVoltageMv + 1;
        if (invalid == 5) bad.coarseVoltageMv = -1;
        if (invalid == 6) bad.coarseVoltageMv = bad.maxVoltageMv + 1;
        PidController c(bad);
        step(c, 0, 12, true);
        assert(c.state().phase == Phase::SensorFault && c.state().commandMv == 0);
    }
    std::puts("Two-stage PID: direct quick, latched handoff, preserved velocity/deadline, exits: PASS");
}
