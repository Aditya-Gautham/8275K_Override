#include <cassert>
#include <cmath>
#include <cstdio>

#include "subsystems/cascade_config.hpp"
#include "cascade/manual_control.hpp"

namespace {
using cascade_manual::Controller;
using cascade_manual::DriverInputs;
void expect(const Controller& controller, std::array<int, 3> voltages) {
    assert(controller.state().commandMv == voltages);
}
void testControl() {
    Controller c(cascade_bringup::initialReversals);
    assert((c.state().reversed == std::array<bool, 3> {true, true, false}));
    DriverInputs i;
    i.enabled = i.positive = true;
    c.update(i);
    expect(c, {-12000, -12000, 12000});
    i.positive = false; i.negative = true;
    c.update(i);
    expect(c, {12000, 12000, -12000});
    i.positive = true;
    c.update(i);
    expect(c, {0, 0, 0});
    c.update({true});
    expect(c, {0, 0, 0});
    c.update({true, true});
    expect(c, {-12000, -12000, 12000});
    c.update({true, false, true});
    expect(c, {12000, 12000, -12000});
    c.stop();
    expect(c, {0, 0, 0});
    assert(!c.state().enabled);
    c.update({false, true});
    expect(c, {0, 0, 0});
    c.update({true, true});
    expect(c, {-12000, -12000, 12000});
}

void testFixedDirections() {
    Controller c(cascade_bringup::initialReversals);
    for (int trial = 0; trial < 100; ++trial) {
        c.update({true, true});
        expect(c, {-12000, -12000, 12000});
        c.update({true, false, true});
        expect(c, {12000, 12000, -12000});
        c.stop();
        expect(c, {0, 0, 0});
        assert(c.state().reversed == cascade_bringup::initialReversals);
    }
}

void testEncoder() {
    namespace cb = cascade_bringup;
    assert(cb::validPorts());
    assert((cb::motorPorts == std::array<int, 3> {11, 12, 21}));
    assert((cb::cartridgeRpm == std::array<int, 3> {200, 100, 100}));
    assert(cb::rotationPort == 10 && cb::inputRevolutionsPerOutput == 2);
    assert(cb::encoderConfig.slackDegrees == 0 && cb::encoderConfig.inchesPerExternalRevolution > 0);
    cascade_estimation::Estimator e(cb::encoderConfig);
    e.initializeAtBottom();
    e.update({10, 900, false, false, false});
    assert(e.state().reference == cascade_estimation::ReferenceStatus::Pending);
    e.update({20, 900, true, true, false});
    assert(e.state().referenceValid && e.state().externalDegrees == 0);
    const double sign = cb::encoderConfig.externalSign; // -1 on the rebuilt lift
    e.update({120, 1620, true, true, false});
    assert(e.state().externalDegrees == 720 * sign);
    assert(e.state().externalDegrees / cb::inputRevolutionsPerOutput == 360 * sign);
    assert(e.state().geometryValid && e.state().heightValid && e.state().extensionValid);
    e.update({220, 540, true, true, false});
    assert(e.state().externalDegrees == -360 * sign);
    e.update({230, 0, false, false, false});
    assert(e.state().reference == cascade_estimation::ReferenceStatus::Lost);
    e.update({240, 540, true, true, false});
    assert(!e.state().referenceValid && !std::isfinite(e.state().externalDegrees));
    e.initializeAtBottom(); // represents explicit program restart at bottom
    e.update({250, 540, true, true, false});
    assert(e.state().referenceValid && e.state().externalDegrees == 0);
    e.update({260, 10000, true, true, false});
    assert(e.state().discontinuity && !e.state().referenceValid);
    // Encoder faults have no route into manual motor commands.
    Controller c(cb::initialReversals);
    c.update({true, true});
    expect(c, {-12000, -12000, 12000});
}

void testMeasuredHeight() {
    namespace cb = cascade_bringup;
    // 2026-10-17 calibration: P10 counts negative while rising.
    const double b0 = cb::bottomHeightIn;
    cascade_estimation::Estimator e(cb::encoderConfig);
    e.initializeAtBottom();
    e.update({10, 0, true, true, false});
    assert(e.state().externalDegrees == 0);
    assert(e.state().extensionIn == 0 && e.state().heightIn == b0);
    e.update({110, -cb::topInputDegrees, true, true, false});
    assert(std::fabs(e.state().externalDegrees - cb::topInputDegrees) < 1e-9);
    assert(std::fabs(e.state().heightIn - cb::topHeightIn) < 1e-6);
    assert(e.state().speedValid);
    e.update({210, -cb::midInputDegrees, true, true, false});
    assert(std::fabs(e.state().heightIn - cb::midHeightIn) < 1e-6); // the mid point is exact by construction
    e.update({310, 0, true, true, false});
    assert(std::fabs(e.state().heightIn - b0) < 1e-9);
    e.initializeAtBottom();
    e.update({320, 7000, true, true, false});
    assert(e.state().heightIn == b0); // a different raw startup reading still zeros extension
    e.update({420, 7000 + 100, true, true, false}); // raw up = carriage down
    assert(e.state().extensionIn < 0 && e.state().heightIn < b0);
    e.update({430, 0, false, false, false});
    assert(!e.state().heightValid && !std::isfinite(e.state().heightIn));
    e.update({440, 7000, true, true, false});
    assert(!e.state().referenceValid && !e.state().heightValid);
    cascade_estimation::Estimator unconfigured;
    unconfigured.initializeAtBottom();
    unconfigured.update({10, 255.8, true, true, false});
    assert(!unconfigured.state().geometryValid && !unconfigured.state().heightValid);
}

void testSlackCompensation() {
    namespace cb = cascade_bringup;
    const double b0 = cb::bottomHeightIn, comp = cb::encoderConfig.extensionCompensationIn;
    assert(comp > 1.0 && comp < 1.5); // ~1.22 in implied by the mid point
    cascade_estimation::Estimator e(cb::encoderConfig);
    e.initializeAtBottom();
    e.update({10, 0, true, true, false});
    const double degreesPerIn = 360 / cb::inchesPerInputRevolution; // raw goes negative while rising
    e.update({110, -1 * degreesPerIn, true, true, false});
    assert(e.state().heightIn == b0); // first inch still inside allowance
    e.update({210, -2 * degreesPerIn, true, true, false});
    assert(std::fabs(e.state().heightIn - (b0 + 2 - comp)) < 1e-9);
    e.update({310, -3 * degreesPerIn, true, true, false});
    assert(std::fabs(e.state().heightIn - (b0 + 3 - comp)) < 1e-9);
    e.update({410, -2.5 * degreesPerIn, true, true, false});
    assert(std::fabs(e.state().heightIn - (b0 + 2.5 - comp)) < 1e-9); // no fresh reverse dead zone
    e.update({510, 0, true, true, false});
    assert(std::fabs(e.state().heightIn - b0) < 1e-9);
    auto noComp = cb::encoderConfig;
    noComp.extensionCompensationIn = 0;
    cascade_estimation::Estimator original(noComp);
    original.initializeAtBottom();
    original.update({10, 0, true, true, false});
    original.update({110, -cb::calibrationInputDeltaDegrees, true, true, false});
    assert(std::fabs(original.state().heightIn - (b0 + cb::calibrationHeightDeltaIn)) < 1e-9);
}
} // namespace

int main() {
    testControl(); testFixedDirections(); testEncoder(); testMeasuredHeight(); testSlackCompensation();
    std::puts("Cascade manual control, startup reference and measured height mapping: PASS");
}
