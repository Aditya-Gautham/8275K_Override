#include <cassert>
#include <cmath>
#include <cstdio>

#include "bringup/cascade_config.hpp"
#include "cascade/manual_control.hpp"

namespace {
using cascade_manual::Controller;
using cascade_manual::DriverInputs;
void expect(const Controller& controller, std::array<int, 3> voltages) {
    assert(controller.state().commandMv == voltages);
}
void press(Controller& controller, char button) {
    DriverInputs i;
    i.enabled = true;
    controller.update(i);
    i.reverse = button == 'B';
    i.capture = button == 'X';
    controller.update(i);
}

void testControl() {
    Controller c(cascade_bringup::initialReversals);
    assert((c.state().reversed == std::array<bool, 3> {false, true, false}));
    DriverInputs i;
    i.enabled = i.positive = true;
    c.update(i);
    expect(c, {12000, -12000, 12000});
    i.positive = false; i.negative = true;
    c.update(i);
    expect(c, {-12000, 12000, -12000});
    i.positive = true;
    c.update(i);
    expect(c, {0, 0, 0});
    press(c, 'B');
    assert((c.state().reversed == std::array<bool, 3> {true, false, true}));
    c.update({true, true});
    expect(c, {-12000, 12000, -12000});
    c.update({true, false, true});
    expect(c, {12000, -12000, 12000});
    c.stop();
    expect(c, {0, 0, 0});
    assert(!c.state().enabled && c.state().reversed[0]);
    c.update({false, true});
    expect(c, {0, 0, 0});
    press(c, 'B');
    c.update({true, true});
    expect(c, {12000, -12000, 12000});
}

void testEdges() {
    Controller c(cascade_bringup::initialReversals);
    DriverInputs i;
    i.enabled = i.positive = i.reverse = true;
    c.update(i); // commands run, modifiers ignored
    assert(c.state().reversed == cascade_bringup::initialReversals);
    i.positive = false;
    c.update(i); // holding ignored buttons after release does not queue them
    assert(c.state().reversed == cascade_bringup::initialReversals);
    i.reverse = false;
    c.update(i);
    i.reverse = true;
    c.update(i);
    c.update(i);
    assert(c.state().reversed[0]); // held B is one flip only
    i.positive = i.capture = true;
    assert(c.update(i)); // capture allowed while moving
    assert(!c.update(i));
    i.enabled = false; i.reverse = false; i.capture = false;
    assert(!c.update(i));
    expect(c, {0, 0, 0});
    i.reverse = true;
    c.update(i);
    i.enabled = true; i.positive = false;
    c.update(i);
    assert(c.state().reversed[0]); // disabled edge not queued
    i.reverse = false;
    c.update(i);
    i.reverse = true;
    c.update(i);
    assert(c.state().reversed == cascade_bringup::initialReversals);
    i.positive = i.negative = true;
    i.reverse = false;
    c.update(i);
    i.reverse = true;
    c.update(i);
    expect(c, {0, 0, 0});
    assert(c.state().reversed == cascade_bringup::initialReversals);
    i.positive = i.negative = false;
    c.update(i);
    assert(c.state().reversed == cascade_bringup::initialReversals);
}

void testEncoder() {
    namespace cb = cascade_bringup;
    assert(cb::validPorts());
    assert((cb::motorPorts == std::array<int, 3> {11, 12, 21}));
    assert((cb::cartridgeRpm == std::array<int, 3> {200, 100, 100}));
    assert(cb::rotationPort == 10 && cb::inputRevolutionsPerOutput == 2);
    assert(cb::encoderConfig.slackDegrees == 0 && cb::encoderConfig.inchesPerExternalRevolution == 0);
    cascade_estimation::Estimator e(cb::encoderConfig);
    e.initializeAtBottom();
    e.update({10, 900, false, false, false});
    assert(e.state().reference == cascade_estimation::ReferenceStatus::Pending);
    e.update({20, 900, true, true, false});
    assert(e.state().referenceValid && e.state().externalDegrees == 0);
    e.update({120, 1620, true, true, false});
    assert(e.state().externalDegrees == 720);
    assert(e.state().externalDegrees / cb::inputRevolutionsPerOutput == 360);
    assert(!e.state().geometryValid && !e.state().heightValid && !e.state().extensionValid);
    e.update({220, 540, true, true, false});
    assert(e.state().externalDegrees == -360);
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
    expect(c, {12000, -12000, 12000});
}
} // namespace

int main() {
    testControl(); testEdges(); testEncoder();
    std::puts("Cascade control, edges and uncalibrated encoder: PASS");
}
