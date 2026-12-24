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
    Controller c(robot::subsystems::cascade_config::initialReversals);
    assert((c.state().reversed == std::array<bool, 3> {false, true, true}));
    DriverInputs i;
    i.enabled = i.positive = true;
    c.update(i);
    expect(c, {12000, -12000, -12000});
    i.positive = false; i.negative = true;
    c.update(i);
    expect(c, {-12000, 12000, 12000});
    i.positive = true;
    c.update(i);
    expect(c, {0, 0, 0});
    c.update({true});
    expect(c, {0, 0, 0});
    c.update({true, true});
    expect(c, {12000, -12000, -12000});
    c.update({true, false, true});
    expect(c, {-12000, 12000, 12000});
    c.stop();
    expect(c, {0, 0, 0});
    assert(!c.state().enabled);
    c.update({false, true});
    expect(c, {0, 0, 0});
    c.update({true, true});
    expect(c, {12000, -12000, -12000});
    // Autonomous output still uses the unchanged 12 V limit.
    c.setVoltage(13000);
    expect(c, {12000, -12000, -12000});
}

void testFixedDirections() {
    Controller c(robot::subsystems::cascade_config::initialReversals);
    for (int trial = 0; trial < 100; ++trial) {
        c.update({true, true});
        expect(c, {12000, -12000, -12000});
        c.update({true, false, true});
        expect(c, {-12000, 12000, 12000});
        c.stop();
        expect(c, {0, 0, 0});
        assert(c.state().reversed == robot::subsystems::cascade_config::initialReversals);
    }
}

void testEncoder() {
    namespace cb = robot::subsystems::cascade_config;
    assert(cb::validPorts());
    assert((cb::motorPorts == std::array<int, 3> {4, 19, 20}));
    assert((cb::cartridgeRpm == std::array<int, 3> {600, 600, 200}));
    assert(cb::rotationPort == 6 && cb::inputRevolutionsPerOutput == 2);
    assert(cb::encoderConfig.slackDegrees == 0 && cb::encoderConfig.inchesPerExternalRevolution > 0);
    cascade_estimation::Estimator e(cb::encoderConfig);
    e.initializeAtBottom();
    e.update({10, 900, false, false, false});
    assert(e.state().reference == cascade_estimation::ReferenceStatus::Pending);
    e.update({20, 900, true, true, false});
    assert(e.state().referenceValid && e.state().externalDegrees == 0);
    const double sign = cb::encoderConfig.externalSign;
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
    expect(c, {12000, -12000, -12000});
}

void testMeasuredHeight() {
    namespace cb = robot::subsystems::cascade_config;
    // Compare the unadjusted archived profile against its own video evidence.
    constexpr double b0 = 6.5; // Actual bottom reference used for the archived ruler run.
    auto archived = cb::encoderConfig;
    archived.bottomHeightIn = b0;
    archived.extensionCompensationIn = b0 - cb::engagedHeightInterceptIn;
    archived.compensationReductionIn = 0;
    cascade_estimation::Estimator e(archived);
    e.initializeAtBottom();
    e.update({10, 0, true, true, false});
    assert(e.state().externalDegrees == 0);
    assert(e.state().extensionIn == 0 && e.state().heightIn == b0);
    e.update({110, 1642.5, true, true, false});
    assert(e.state().externalDegrees == 1642.5);
    assert(std::fabs(e.state().heightIn - 34.46532632376743) < 1e-6); // IMG_1989 paused ruler read: 35 in.
    assert(e.state().speedValid);
    e.update({210, 331.26, true, true, false});
    assert(std::fabs(e.state().heightIn - 8.75) < 0.5); // IMG_1989 held-out low ruler reading.
    assert(e.state().speedIps < 0);
    e.update({310, 0, true, true, false});
    assert(std::fabs(e.state().heightIn - b0) < 1e-9);
    e.initializeAtBottom();
    e.update({320, 7000, true, true, false});
    assert(e.state().heightIn == b0); // a different raw startup reading still zeros extension
    e.update({420, 7000 - 100, true, true, false});
    assert(e.state().externalDegrees == -100); // Signed encoder remains available for debugging.
    assert(e.state().extensionIn < 0 && e.state().heightIn < b0);
    e.update({520, 7000 + 190, true, true, false});
    assert(e.state().externalDegrees == 190 &&
           std::fabs(e.state().heightIn - (b0 + 190 * (cb::inchesPerInputDegree -
                     archived.extensionCompensationIn / archived.compensationTransitionDegrees))) < 1e-9);
    e.update({530, 0, false, false, false});
    assert(!e.state().heightValid && !std::isfinite(e.state().heightIn));
    e.update({540, 7000, true, true, false});
    assert(!e.state().referenceValid && !e.state().heightValid);
    cascade_estimation::Estimator unconfigured;
    unconfigured.initializeAtBottom();
    unconfigured.update({10, 255.8, true, true, false});
    assert(!unconfigured.state().geometryValid && !unconfigured.state().heightValid);
}

void testNoFlatBottomBand() {
    namespace cb = robot::subsystems::cascade_config;
    const double b0 = cb::bottomHeightIn, join = cb::nearBottomJoinDegrees;
    cascade_estimation::Estimator e(cb::encoderConfig);
    e.initializeAtBottom();
    e.update({10, 0, true, true, false});
    e.update({110, 40, true, true, false});
    assert(e.state().heightIn > b0 && e.state().speedIps > 0);
    e.update({210, 200, true, true, false});
    const double at200 = e.state().heightIn;
    assert(at200 > b0 + cb::returnHomeConfig.toleranceIn);
    e.update({310, join - 0.01, true, true, false});
    const double belowJoin = e.state().heightIn;
    e.update({410, join, true, true, false});
    assert(std::fabs(e.state().heightIn -
                     (cb::engagedHeightInterceptIn + join * cb::inchesPerInputDegree +
                      cb::compensationReductionIn)) < 1e-9);
    assert(e.state().heightIn > belowJoin && e.state().heightIn - belowJoin < 0.001);
    e.update({510, join + 0.01, true, true, false});
    assert(std::fabs(e.state().heightIn -
                     (cb::engagedHeightInterceptIn + (join + 0.01) * cb::inchesPerInputDegree +
                      cb::compensationReductionIn)) < 1e-9);
    e.update({610, 200, true, true, false});
    assert(std::fabs(e.state().heightIn - at200) < 1e-9 && e.state().speedIps < 0);
    e.update({710, 0, true, true, false});
    assert(std::fabs(e.state().heightIn - b0) < 1e-9);
    e.update({810, -40, true, true, false});
    assert(std::fabs(e.state().heightIn - (b0 - 40 * cb::nearBottomInchesPerDegree)) < 1e-9);

    auto invalidBlend = cb::encoderConfig;
    invalidBlend.compensationTransitionDegrees = 160; // Would make low-end slope negative.
    cascade_estimation::Estimator invalid(invalidBlend);
    invalid.initializeAtBottom();
    invalid.update({10, 0, true, true, false});
    assert(!invalid.state().geometryValid && !invalid.state().heightValid);
    auto invalidReduction = cb::encoderConfig;
    invalidReduction.compensationReductionFullDegrees = 0;
    cascade_estimation::Estimator invalidRamp(invalidReduction);
    invalidRamp.initializeAtBottom();
    invalidRamp.update({10, 0, true, true, false});
    assert(!invalidRamp.state().geometryValid && !invalidRamp.state().heightValid);
    auto noComp = cb::encoderConfig;
    noComp.extensionCompensationIn = 0;
    noComp.compensationReductionIn = 0;
    cascade_estimation::Estimator original(noComp);
    original.initializeAtBottom();
    original.update({10, 0, true, true, false});
    original.update({110, 360, true, true, false});
    assert(std::fabs(original.state().heightIn - (b0 + 7.08636595938713)) < 1e-9);
}

void testCompensationReduction() {
    namespace cb = robot::subsystems::cascade_config;
    // Check the ramp midpoint, its end, and the unchanged upper-line slope.
    cascade_estimation::Estimator e(cb::encoderConfig);
    e.initializeAtBottom();
    e.update({10, 720, true, true, false});
    assert(e.state().heightIn == 6.0);
    e.update({110, 720 + 120, true, true, false});
    assert(std::fabs(e.state().heightIn - 8.288124518269) < 1e-8);
    e.update({210, 720 + 240, true, true, false});
    assert(std::fabs(e.state().heightIn - 10.576249036538) < 1e-8);
    e.update({310, 720 + 1458.83498975, true, true, false});
    assert(std::fabs(e.state().heightIn - 33.175) < 1e-8);
    e.update({410, 720 + 240, true, true, false});
    assert(std::fabs(e.state().heightIn - 10.576249036538) < 1e-8);
    e.update({510, 720, true, true, false});
    assert(std::fabs(e.state().heightIn - 6.0) < 1e-9);
}
} // namespace

int main() {
    testControl(); testFixedDirections(); testEncoder(); testMeasuredHeight(); testNoFlatBottomBand();
    testCompensationReduction();
    std::puts("Cascade manual control, startup reference and measured height mapping: PASS");
}
