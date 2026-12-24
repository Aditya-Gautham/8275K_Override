#include <cassert>
#include <cstdio>
#include "cascade/breakaway.hpp"
#include "subsystems/cascade_config.hpp"

using namespace cascade_breakaway;
namespace {
cascade_estimation::CascadeState feedback(uint32_t now, double in, double deg) {
    cascade_estimation::CascadeState f;
    f.timestampMs = now; f.heightIn = in; f.externalDegrees = deg;
    f.referenceValid = f.heightValid = f.externalConnected = true;
    return f;
}

Controller make(double limit = 37.5) {
    return Controller(6.5, limit, robot::subsystems::cascade_config::breakawayTransferConfig);
}

void run(Controller& c, uint32_t now, double in, double deg) {
    c.update(now, true, false, true, feedback(now, in, deg));
}

void testRampAndTransfer() {
    auto c = make();
    c.update(0, true, true, true, feedback(0, 6.5, 0));
    assert(c.state().phase == Phase::LowRest && c.state().commandMv == 0);
    run(c, 350, 6.5, 0);
    assert(c.state().phase == Phase::RampUp && c.state().commandMv == 250);
    // Wind slack at 0.25 V but don't count that as carriage lift.
    run(c, 400, 6.5, 4);
    run(c, 440, 6.5, 4);
    assert(c.state().upShaftMv == 250 && c.state().upMv == 0);
    run(c, 490, 6.5, 4);
    assert(c.state().commandMv == 500);
    run(c, 620, 6.64, 230);
    run(c, 640, 6.65, 231);
    assert(c.state().commandMv == 500); // Candidate froze the plateau.
    run(c, 660, 6.68, 233);
    assert(c.state().phase == Phase::UpHold && c.state().commandMv == 0);
    assert(c.state().upMv == 500 && c.state().targetIn == 36.5);
    run(c, 1010, 6.68, 233);
    assert(c.state().phase == Phase::Transfer && c.state().commandMv == 6000);
    for (uint32_t t = 1020; t <= 2200; t += 10) {
        const double height = 6.68 + (36.5 - 6.68) * (t - 1010) / (2200 - 1010);
        run(c, t, height, 233 + (height - 6.68) * 50);
        assert(c.state().commandMv >= 0 && c.state().commandMv <= 6000);
    }
    assert(c.state().phase == Phase::HighRest && c.state().commandMv == 0);
    run(c, 2205, 36.5, 1740);
    run(c, 2555, 36.5, 1740);
    assert(c.state().phase == Phase::RampDown && c.state().commandMv == -250);
    run(c, 2600, 36.32, 1731);
    run(c, 2640, 36.25, 1728);
    assert(c.state().phase == Phase::Complete && c.state().commandMv == 0);
    assert(c.state().downMv == -250 && c.state().downShaftMv == -250);
    run(c, 2760, 36.24, 1727);
    assert(c.state().phase == Phase::Complete && c.state().commandMv == 0);
}

void testFaultsAndCap() {
    auto atRamp = [] {
        auto c = make();
        c.update(0, true, true, true, feedback(0, 6.5, 0));
        run(c, 350, 6.5, 0);
        return c;
    };
    auto c = make();
    c.update(0, false, true, true, feedback(0, 6.5, 0));
    assert(c.state().phase == Phase::Idle && c.state().commandMv == 0);
    c = atRamp();
    c.update(400, false, false, true, feedback(400, 6.5, 0));
    assert(c.state().phase == Phase::Cancelled && c.state().commandMv == 0);
    run(c, 450, 6.5, 0);
    assert(c.state().commandMv == 0); // No resume on re-enable.
    for (bool validSensor : {false, true}) {
        c = atRamp();
        auto f = feedback(400, 6.5, 0);
        f.referenceValid = validSensor;
        c.update(400, true, false, !validSensor, f);
        assert(c.state().phase == Phase::SensorFault && c.state().commandMv == 0);
    }
    c = atRamp();
    run(c, 400, 6.5, -4);
    assert(c.state().phase == Phase::Limit && c.state().commandMv == 0);
    c = make(36.0);
    c.update(0, true, true, true, feedback(0, 6.5, 0));
    assert(c.state().phase == Phase::Limit && c.state().commandMv == 0);
    c = atRamp();
    for (unsigned i = 1; i <= 24; ++i) {
        run(c, 350 + i * stepMs, 6.5, 0);
        assert(c.state().commandMv <= ceilingMv);
    }
    assert(c.state().phase == Phase::NoBreakaway && c.state().commandMv == 0);
    c = atRamp();
    run(c, timeoutMs, 6.5, 0);
    assert(c.state().phase == Phase::TimedOut && c.state().commandMv == 0);
}
}

int main() {
    testRampAndTransfer();
    testFaultsAndCap();
    std::puts("Cascade breakaway: onset vs shaft slack, PID handoff, signed results and zero-on-exit PASS");
}
