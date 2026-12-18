// The runner includes all of cascade.cpp below. Only hardware I/O is fake;
// the real estimator, PID/controllers, request API, sampler and claw run here.
#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <limits>
#include <string_view>
#include <vector>
#include "pros/adi.hpp"
#include "pros/rtos.h"
#include "robot/cascade_capture.hpp"
#include "robot/toggle_view.hpp"
#include "subsystems/claw.hpp"

#define PROS_ERR (std::numeric_limits<std::int32_t>::max())
#define PROS_ERR_F (std::numeric_limits<double>::infinity())
#define TIMEOUT_MAX (std::numeric_limits<std::uint32_t>::max())

namespace fixture {
inline bool autonomous = true, driver = false;
inline bool rotationConnected = true, rotationValid = true;
inline int missingMotorPort = 0;
inline std::int32_t rotationPosition = 0;
inline std::int32_t bottomInput = 0; // Normally open.
inline bool opticalInstalled = false;
inline int opticalPort = 0;
inline double opticalHue = 55.;
inline double opticalSaturation = .9;
inline int opticalProximity = 151;
inline unsigned rotationResets = 0;
inline std::function<void()> delayHook;
inline unsigned delays = 0;
inline cascade_capture::Sample lastSample;
}

namespace pros {
namespace adi {
struct DigitalIn {
    explicit DigitalIn(std::uint8_t port) { assert(port == 'H'); }
    std::int32_t get_value() const { return fixture::bottomInput; }
};
}
enum class MotorGears { green, red, blue };
enum class MotorBrake { coast, brake, hold, invalid };
enum class MotorUnits { degrees, rotations };
enum class DeviceType { motor, none };
struct Device {
    static DeviceType get_plugged_type(int port) {
        return port == fixture::missingMotorPort ? DeviceType::none : DeviceType::motor;
    }
};
struct Motor {
    Motor(int, MotorGears) {}
    MotorBrake mode = MotorBrake::hold, modeAtOutput = MotorBrake::invalid;
    int voltage = 0;
    unsigned modeReads = 0, modeWrites = 0;
    std::vector<int> outputs;
    MotorBrake get_brake_mode() { ++modeReads; return mode; }
    void set_brake_mode(MotorBrake value) { ++modeWrites; mode = value; }
    int brake() { voltage = 0; modeAtOutput = mode; outputs.push_back(0); return 1; }
    int move_voltage(int value) { voltage = value; modeAtOutput = mode; outputs.push_back(value); return 1; }
    std::int32_t get_raw_position(std::uint32_t* stamp) { *stamp = c::nowMs; return 0; }
    double get_position() { return 0; }
    MotorUnits get_encoder_units() { return MotorUnits::degrees; }
    double get_actual_velocity() { return 0; }
    int get_voltage() { return voltage; }
    int get_current_draw() { return 0; }
    double get_temperature() { return 25; }
};
struct Rotation {
    explicit Rotation(int) {}
    bool is_installed() const { return fixture::rotationConnected; }
    std::int32_t reset_position() {
        ++fixture::rotationResets;
        fixture::rotationPosition = 0;
        return 1;
    }
    std::int32_t get_position() const {
        return fixture::rotationValid ? fixture::rotationPosition : PROS_ERR;
    }
};
struct Optical {
    explicit Optical(int port) { fixture::opticalPort = port; }
    bool is_installed() const { return fixture::opticalInstalled; }
    int disable_gesture() const { return 1; }
    int set_integration_time(double) const { return 1; }
    int set_led_pwm(unsigned) const { return 1; }
    double get_hue() const { return fixture::opticalHue; }
    double get_saturation() const { return fixture::opticalSaturation; }
    int get_proximity() const { return fixture::opticalProximity; }
};
struct Mutex {
    bool take(std::uint32_t) { return true; }
    bool give() { return true; }
};
inline std::uint32_t millis() { return pros::c::nowMs; }
inline std::uint32_t micros() { return millis() * 1000; }
inline void delay(std::uint32_t milliseconds) {
    pros::c::nowMs += milliseconds;
    ++fixture::delays;
    assert(fixture::delays < 2000); // Fail a hung public wait deterministically.
    if (fixture::delayHook) fixture::delayHook();
}
struct Task {
    Task(void (*)(), const char*) {} // The harness explicitly drives each tick.
    static void delay_until(std::uint32_t* previous, std::uint32_t period) {
        *previous += period;
    }
};
}

namespace robot {
bool autonomousEnabled() { return fixture::autonomous; }
bool fieldAutonomousEnabled() { return fixture::autonomous; }
bool driverEnabled() { return fixture::driver; }
}
namespace cascade_capture {
void initialize() {}
void append(const Sample& sample) { fixture::lastSample = sample; }
}
robot::subsystems::Claw manualClaw;

#include "cascade_adapter_under_test.inc"

namespace {
using namespace cascade_bringup;
using cascade_home::Phase;
using robot::subsystems::ClawPosition;

void pump() {
    cascade_bringup::sample();
    manualClaw.serviceOutput();
}
void tick(std::uint32_t elapsed = 10) {
    pros::c::nowMs += elapsed;
    pump();
}
void setHeight(double height) {
    const double extension = height - bottomHeightIn;
    const double correctedSlope = nearBottomInchesPerDegree +
                                 compensationReductionIn / compensationReductionFullDegrees;
    double degrees;
    if (extension < 0) degrees = extension / nearBottomInchesPerDegree;
    else if (extension <= compensationReductionFullDegrees * correctedSlope)
        degrees = extension / correctedSlope;
    else if (extension <= nearBottomJoinDegrees * nearBottomInchesPerDegree + compensationReductionIn)
        degrees = (extension - compensationReductionIn) / nearBottomInchesPerDegree;
    else degrees = (extension + extensionCompensationIn - compensationReductionIn) / inchesPerInputDegree;
    fixture::rotationPosition = std::int32_t(std::lround(degrees * 100.0));
}
void at(double height, std::uint32_t elapsed = 10) {
    setHeight(height);
    tick(elapsed);
}
void boot(double height = 20) {
    pros::c::nowMs = 1000;
    manualClaw.initialize();
    manualClaw.beginAutonomousControl();
    initialize();
    tick(); // The adapter resets P6 first, then references its next sample.
    assert(status().encoder.referenceValid);
    at(height, 50); // Stay below the real estimator's discontinuity limit.
    assert(status().encoder.heightValid);
    assert(std::fabs(status().encoder.heightIn - height) < 0.001);
    assert(fixture::rotationResets == 1);
    manualClaw.serviceOutput();
    pros::adi::valveWrites.clear();
    for (auto& motor : cascade_bringup::motors) motor.outputs.clear();
}
void assertMotorCommand(int logicalVoltage) {
    const auto state = status();
    for (unsigned i = 0; i < 3; ++i) {
        const int expected = initialReversals[i] ? -logicalVoltage : logicalVoltage;
        assert(state.control.commandMv[i] == expected);
        assert(cascade_bringup::motors[i].voltage == expected);
    }
}
void assertHalfMotorDown() {
    const std::array<int, 3> expected {0, 0, 12000}; // P20 reverses the logical down command.
    assert(status().control.commandMv == expected);
    assert(fixture::lastSample.commandMv == expected);
    assert(fixture::lastSample.logicalCommandMv == -12000);
    for (unsigned i = 0; i < 3; ++i) assert(motors[i].voltage == expected[i]);
}
void assertCommand(int logicalVoltage) {
    assert(status().autonomousHeight.commandMv == logicalVoltage);
    assertMotorCommand(logicalVoltage);
}
void assertStopped() {
    for (const auto& motor : cascade_bringup::motors) assert(motor.voltage == 0);
}
void assertBrake(pros::MotorBrake mode) {
    for (const auto& motor : motors) assert(motor.mode == mode && motor.modeAtOutput == mode);
}
unsigned openWrites() {
    unsigned count = 0;
    for (const auto& write : pros::adi::valveWrites)
        if (write.port == 'H' && write.value) ++count;
    return count;
}
void start(double threshold = 15, std::uint32_t timeout = 3000) {
    assert(startLowerToBottom(timeout, {.openClawBelowIn = threshold}));
    assert(clawReleaseStatus() == ReleaseStatus::Pending);
    assert(heightMotionHealthy());
    tick();
}
void assertNoFutureRelease(double height = 10) {
    const auto count = openWrites();
    at(height, 50);
    tick();
    assert(openWrites() == count);
}

void profile() {
    boot();
    assert(scoringLowerConfig.coarseVoltageMv == 6000);
    assert(scoringLowerConfig.quickDistanceIn == 5);
    assert(scoringLowerConfig.quickMinVoltageMv == 2000);
    const std::array original{pros::MotorBrake::brake, pros::MotorBrake::coast,
                              pros::MotorBrake::hold};
    for (unsigned i = 0; i < 3; ++i) cascade_bringup::motors[i].mode = original[i];
    start();
    assertCommand(-6000);
    assertBrake(pros::MotorBrake::coast);
    const auto brakeWrites = cascade_bringup::motors[0].modeWrites;
    at(17);
    assert(clawReleaseStatus() == ReleaseStatus::Pending && openWrites() == 0);
    at(14); // Skip across the threshold without ever sampling equality.
    assert(clawReleaseStatus() == ReleaseStatus::OpenCommanded && openWrites() == 1);
    assert(manualClaw.position() == ClawPosition::Open);
    assert(status().autonomousHeight.active());
    assert(std::fabs(status().autonomousTargetIn - bottomHeightIn) < 0.0001);
    assertCommand(-6000); // Release did not end or slow the bottom return.
    const auto delayCount = fixture::delays;
    assert(waitForClawRelease() && fixture::delays == delayCount);
    at(17);
    at(14);
    assert(openWrites() == 1); // Repeated crossings cannot re-fire.
    manualClaw.close();
    manualClaw.serviceOutput();
    at(10);
    assert(manualClaw.position() == ClawPosition::Closed && openWrites() == 1);
    at(8);
    for (unsigned i = 0; i < 35; ++i) tick(); // Let QUICK's velocity damping settle.
    assert(status().autonomousHeight.commandMv < 0);
    assert(std::abs(status().autonomousHeight.commandMv) < 4000);
    assert(cascade_bringup::motors[0].modeWrites == brakeWrites);
    at(bottomHeightIn + 0.2);
    assert(status().autonomousHeight.phase == Phase::Completed);
    assert(waitForHeight());
    assertStopped();
    for (unsigned i = 0; i < 3; ++i) {
        assert(cascade_bringup::motors[i].mode == original[i]);
        assert(cascade_bringup::motors[i].modeAtOutput == original[i]);
    }
    assertNoFutureRelease();
    assertStopped();
    assert(fixture::rotationResets == 1);
}

void strictThreshold() {
    boot(20);
    // Include a representable sensor height that would round upward if an
    // adapter silently narrowed this double option to a float. Equality must
    // remain non-triggering for the actual caller-supplied threshold.
    for (unsigned i = 1; i < 100 &&
         double(float(status().encoder.heightIn)) <= status().encoder.heightIn; ++i)
        at(20 + i * 0.001);
    const double exactlyMeasuredHeight = status().encoder.heightIn;
    assert(double(float(exactlyMeasuredHeight)) > exactlyMeasuredHeight);
    start(exactlyMeasuredHeight);
    assert(clawReleaseStatus() == ReleaseStatus::Pending && openWrites() == 0);
    tick();
    assert(clawReleaseStatus() == ReleaseStatus::Pending && openWrites() == 0);
    at(19.9);
    assert(clawReleaseStatus() == ReleaseStatus::OpenCommanded && openWrites() == 1);
}

void alreadyBelow() {
    boot(12);
    start();
    assert(clawReleaseStatus() == ReleaseStatus::OpenCommanded && openWrites() == 1);
    assert(status().autonomousHeight.active());
    assertCommand(-6000);
}

void bottom(double height) {
    boot(height);
    start(10);
    assert(clawReleaseStatus() == ReleaseStatus::OpenCommanded && openWrites() == 1);
    assert(status().autonomousHeight.phase == Phase::Completed);
    assert(waitForHeight());
    assertStopped();
    assertBrake(pros::MotorBrake::hold);
    for (const auto& motor : cascade_bringup::motors)
        for (const int voltage : motor.outputs) assert(voltage == 0);
    assertNoFutureRelease(bottomHeightIn);
}

void quickProfile() {
    boot(bottomHeightIn + 4.2);
    start(12);
    assert(std::abs(status().autonomousHeight.commandMv + 3360) <= 1);
    assertBrake(pros::MotorBrake::coast);
    assert(status().autonomousHeight.active());
}

void quickFloor() {
    boot(bottomHeightIn + 0.7);
    start(10);
    assertCommand(-2000); // 0.7-inch error would otherwise command only ~560 mV.
    at(bottomHeightIn + 0.4);
    assert(status().autonomousHeight.phase == Phase::Completed);
    assertStopped();
    assertBrake(pros::MotorBrake::hold);
}

void finalSample() {
    boot(8);
    start(bottomHeightIn + 0.7);
    assert(clawReleaseStatus() == ReleaseStatus::Pending);
    at(bottomHeightIn + 0.2); // Cross both the release threshold and stop band.
    assert(status().autonomousHeight.phase == Phase::Completed);
    assert(clawReleaseStatus() == ReleaseStatus::OpenCommanded && openWrites() == 1);
    assert(waitForClawRelease() && waitForHeight());
    assertStopped();
    assertBrake(pros::MotorBrake::hold);
}

void validation() {
    // A delayed old tick cannot publish an outcome into a new request's state.
    detail::ReleaseRecord outcomes;
    outcomes.store(100, ReleaseStatus::Pending);
    outcomes.store(101, ReleaseStatus::Pending);
    assert(!outcomes.finish(100, ReleaseStatus::Superseded));
    assert(outcomes.load() == ReleaseStatus::Pending);
    assert(outcomes.finish(101, ReleaseStatus::OpenCommanded));
    assert(!outcomes.finish(101, ReleaseStatus::Cancelled));
    assert(outcomes.load() == ReleaseStatus::OpenCommanded);
    boot();
    const auto nan = std::numeric_limits<double>::quiet_NaN();
    const auto inf = std::numeric_limits<double>::infinity();
    for (const double threshold : {nan, inf, -inf, -1.0, bottomHeightIn, bottomHeightIn + scoringLowerConfig.toleranceIn})
        assert(!startLowerToBottom(3000, {.openClawBelowIn = threshold}));
    assert(!startLowerToBottom(3000, {}));
    assert(!startLowerToBottom(0, {.openClawBelowIn = 15}));
    assert(!startLowerToBottom(10001, {.openClawBelowIn = 15}));
    fixture::autonomous = false;
    assert(!startLowerToBottom(3000, {.openClawBelowIn = 15}));
    fixture::autonomous = true;
    start();
    const auto accepted = requestedHeightEpoch.load();
    assert(!startLowerToBottom(3000, {.openClawBelowIn = 3}));
    assert(!startMoveToHeight(std::numeric_limits<double>::quiet_NaN()));
    assert(requestedHeightEpoch.load() == accepted);
    assert(heightMotionHealthy()); // Rejection cannot poison the accepted request.
    at(17);
    assert(clawReleaseStatus() == ReleaseStatus::Pending && openWrites() == 0);
    at(14);
    assert(clawReleaseStatus() == ReleaseStatus::OpenCommanded && openWrites() == 1);
}

void directClose() {
    boot();
    start();
    manualClaw.close(); // Even closing an already-closed claw is an explicit override.
    manualClaw.serviceOutput();
    at(14, 20);
    assert(clawReleaseStatus() == ReleaseStatus::Superseded);
    assert(!waitForClawRelease());
    assert(status().autonomousHeight.active());
    assertCommand(-6000);
    assert(manualClaw.position() == ClawPosition::Closed && openWrites() == 0);
    at(8, 20);
    at(bottomHeightIn + 0.2);
    assert(status().autonomousHeight.phase == Phase::Completed);
    assert(waitForHeight());
    assertNoFutureRelease();
}

void cancel() {
    boot();
    start();
    stop();
    at(14, 20);
    assert(clawReleaseStatus() == ReleaseStatus::Cancelled);
    assert(!waitForClawRelease() && !waitForHeight());
    assertStopped();
    assertBrake(pros::MotorBrake::hold);
    assert(openWrites() == 0);
    assert(startMoveToHeight(10));
    tick();
    assertCommand(-1800);
    at(10);
    assert(openWrites() == 0); // An ordinary later request cannot inherit the trigger.
}

void cancelRestart(bool active = false) {
    boot();
    assert(startLowerToBottom(3000, {.openClawBelowIn = 15}));
    if (active) tick();
    const unsigned first = requestedHeightEpoch.load();
    stop(); // The replacement is accepted before cancellation reaches the sampler.
    assert(startLowerToBottom(3000, {.openClawBelowIn = 9}));
    assert(requestedHeightEpoch.load() != first);
    at(14, 20);
    assert(clawReleaseStatus() == ReleaseStatus::Pending && openWrites() == 0);
    assertCommand(-6000);
    at(10);
    at(8.5);
    assert(clawReleaseStatus() == ReleaseStatus::OpenCommanded && openWrites() == 1);
    at(bottomHeightIn + 0.2);
    assert(waitForHeight());
    const unsigned second = requestedHeightEpoch.load();
    assert(startLowerToBottom(3000, {.openClawBelowIn = 10}));
    assert(requestedHeightEpoch.load() != second); // Every accepted request has its own identity.
    tick();
    assert(waitForClawRelease());
}

void queuedStop() {
    boot(10);
    assert(startLowerToBottom(3000, {.openClawBelowIn = 15}));
    pros::c::nowMs += 10;
    cascade_bringup::sample(); // Publish the open intent, but do not pump the valve yet.
    assert(clawReleaseStatus() == ReleaseStatus::OpenCommanded);
    assert(openWrites() == 0);
    stop(); // The consumed command is still cancellable until the sole writer applies it.
    manualClaw.serviceOutput();
    assert(manualClaw.position() == ClawPosition::Closed && openWrites() == 0);
    tick();
    assertStopped();
    assertBrake(pros::MotorBrake::hold);
    assertNoFutureRelease(8);
}

void acknowledgedRelease(bool replace) {
    boot(10);
    assert(startLowerToBottom(3000, {.openClawBelowIn = 15}));
    pros::c::nowMs += 10;
    cascade_bringup::sample(); // Publish the release without pumping the valve writer.
    assert(clawReleaseStatus() == ReleaseStatus::OpenCommanded && openWrites() == 0);
    fixture::delayHook = [] { manualClaw.serviceOutput(); };
    assert(waitForClawRelease());
    fixture::delayHook = {};
    assert(openWrites() == 1); // Success cannot mean an unapplied, still-cancellable intent.
    if (!replace) stop();
    assert(startMoveToHeight(20)); // Immediate scoring follow-up must not undo release.
    tick();
    assert(openWrites() == 1 && manualClaw.position() == ClawPosition::Open);
    assertCommand(8400);
    manualClaw.close(); manualClaw.serviceOutput();
    assertNoFutureRelease(14);
    assert(manualClaw.position() == ClawPosition::Closed);
}

void replace(bool pending) {
    boot();
    assert(startLowerToBottom(3000, {.openClawBelowIn = 15}));
    if (!pending) tick();
    const unsigned oldToken = requestedHeightEpoch.load();
    // Latest valid requests replace both pending and running drops, atomically.
    assert(startLowerToBottom(2000, {.openClawBelowIn = 9}));
    assert(requestedHeightEpoch.load() != oldToken);
    at(14, 20);
    assert(clawReleaseStatus() == ReleaseStatus::Pending && openWrites() == 0);
    assertCommand(-6000);
    at(8.5, 30);
    assert(clawReleaseStatus() == ReleaseStatus::OpenCommanded && openWrites() == 1);
    assert(status().autonomousHeight.active());

    manualClaw.close(); manualClaw.serviceOutput();
    assert(startLowerToBottom(3000, {.openClawBelowIn = 8}));
    tick();
    assert(startMoveToHeight(12)); // Ordinary motion must remove the armed event.
    at(7.5);
    assert(clawReleaseStatus() == ReleaseStatus::None);
    assert(openWrites() == 1 && manualClaw.position() == ClawPosition::Closed);
    assertCommand(8400);
}

void replacedWaiter() {
    boot(); start();
    const unsigned oldToken = requestedHeightEpoch.load();
    fixture::delayHook = [] {
        fixture::delayHook = {};
        assert(startLowerToBottom(2000, {.openClawBelowIn = 9}));
    };
    assert(!waitForClawRelease());
    assert(requestedHeightEpoch.load() != oldToken);
    assert(heightMotionHealthy() && clawReleaseStatus() == ReleaseStatus::Pending);
    at(14, 20);
    assertCommand(-6000);
    assert(openWrites() == 0);
    at(8.5, 30);
    assert(waitForClawRelease() && openWrites() == 1);
}

void timeout() {
    boot();
    start(15, 30);
    tick();
    at(17);
    at(14, 10); // Threshold crossing on the timeout tick must not release.
    assert(status().autonomousHeight.phase == Phase::TimedOut);
    assert(clawReleaseStatus() == ReleaseStatus::TimedOut);
    assert(!waitForClawRelease());
    assertStopped();
    assertBrake(pros::MotorBrake::hold);
    assert(openWrites() == 0);
    assertNoFutureRelease();
}

void sensorFault(std::string_view type) {
    boot();
    start();
    if (type == "disconnect") fixture::rotationConnected = false;
    else if (type == "invalid_read") fixture::rotationValid = false;
    else setHeight(100); // A physically impossible encoder discontinuity.
    tick();
    assert(status().autonomousHeight.phase == Phase::SensorFault);
    assert(clawReleaseStatus() == ReleaseStatus::SensorFault);
    assert(!waitForClawRelease());
    assertStopped();
    assertBrake(pros::MotorBrake::hold);
    assert(openWrites() == 0);
    fixture::rotationConnected = fixture::rotationValid = true;
    assertNoFutureRelease();
    assert(!status().encoder.referenceValid); // No automatic re-zero after reference loss.
}

void disabled() {
    boot();
    start();
    fixture::autonomous = false;
    at(14, 20);
    assert(clawReleaseStatus() == ReleaseStatus::Cancelled);
    assert(!waitForClawRelease());
    assertStopped();
    assertBrake(pros::MotorBrake::hold);
    assert(openWrites() == 0);
    fixture::autonomous = true;
    assertNoFutureRelease();
    assertStopped();
}

void driverB() {
    boot();
    start();
    fixture::autonomous = false;
    fixture::driver = true;
    manualClaw.beginDriverControl(false);
    assert(manualClaw.updateDriverInput(true, true));
    manualClaw.serviceOutput();
    assert(manualClaw.position() == ClawPosition::Open && openWrites() == 1);
    at(14, 20);
    assert(clawReleaseStatus() != ReleaseStatus::Pending);
    assert(clawReleaseStatus() != ReleaseStatus::OpenCommanded);
    assertStopped();
    assert(!manualClaw.updateDriverInput(true, true));
    assert(!manualClaw.updateDriverInput(true, false));
    assert(manualClaw.updateDriverInput(true, true));
    manualClaw.serviceOutput();
    assert(manualClaw.position() == ClawPosition::Closed);
    assertNoFutureRelease();
    assert(manualClaw.position() == ClawPosition::Closed && openWrites() == 1);
}

void waits() {
    boot();
    start();
    std::vector<double> heights{19, 17, 14};
    unsigned index = 0;
    fixture::delayHook = [&] {
        assert(index < heights.size());
        setHeight(heights[index++]);
        pump();
    };
    assert(waitForClawRelease());
    assert(index == heights.size());
    assert(status().autonomousHeight.active() && openWrites() == 1);
    heights = {12, 8, bottomHeightIn + 0.2};
    index = 0;
    assert(waitForHeight());
    assert(index == heights.size());
    assert(status().autonomousHeight.phase == Phase::Completed);
    assertStopped();
    fixture::delayHook = {};
}

void stalledSampler() {
    boot();
    start();
    assert(!waitForClawRelease()); // Clock advances, but no sensor/output task ticks.
    assert(fixture::delays > 0 && fixture::delays <= 311);
    assertNoFutureRelease(14);
    assert(clawReleaseStatus() != ReleaseStatus::Pending);
    assert(clawReleaseStatus() != ReleaseStatus::OpenCommanded);
    assert(openWrites() == 0);
    assertStopped();
}

void legacyVoltage() {
    boot();
    assert(startMoveToHeight(10));
    tick();
    assertCommand(-1800);
    assertBrake(pros::MotorBrake::hold);
    stop(); tick();
    assert(startMoveToHeight(25));
    tick();
    assertCommand(8400);
    stop(); tick();
    assert(startRaiseFullSpeed(25));
    tick();
    assertCommand(12000);
    stop(); tick();
    assert(startMoveToHeight(10, 1500, {.minVoltage = 2, .maxVoltage = 6}));
    tick();
    assertCommand(-2000);
    stop(); tick();
    assert(startMoveToHeight(25, 1500, {.minVoltage = 2, .maxVoltage = 6}));
    tick();
    assertCommand(6000);
    stop(); tick();
    assert(startMoveToHeight(25, 1500, 9000));
    tick();
    assertCommand(9000);
    stop(); tick();
    assert(startMoveToHeight(10));
    tick();
    assertCommand(-1800);
    assertBrake(pros::MotorBrake::hold);
    assert(clawReleaseStatus() == ReleaseStatus::None && openWrites() == 0);
}

void legacyBelowFloor() {
    boot(bottomHeightIn);
    assert(startMoveToHeight(bottomHeightIn - 1));
    tick();
    assert(status().autonomousTargetIn == bottomHeightIn);
    assert(status().autonomousHeight.phase == Phase::Completed);
    assertStopped();
}

void driverHomeButton() {
    boot(15);
    fixture::autonomous = false;
    fixture::driver = true;
    manualClaw.beginDriverControl(false);
    updateDriverInputs({true, false, false}, true);
    tick();
    assert(returnHomeActive());
    assert(status().returnHome.commandMv == -11000);
    assertMotorCommand(-11000);
    assertBrake(pros::MotorBrake::hold);
    assert(fixture::lastSample.driverHome == Phase::Running);
    assert(fixture::lastSample.logicalCommandMv == -11000);
    updateDriverInputs({true, false, false});
    at(8, 30);
    updateDriverInputs({true, false, false});
    fixture::rotationPosition = 20000; // +200°, inside the old false-bottom plateau.
    tick();
    assert(returnHomeActive());
    assertMotorCommand(-11000);
    updateDriverInputs({true, false, false});
    fixture::rotationPosition = 4000; // +40° was inside the previous band; now it is outside.
    tick();
    assert(returnHomeActive());
    updateDriverInputs({true, false, false});
    at(bottomHeightIn + 0.2);
    assert(returnHomeActive()); // The old encoder stop band is no longer completion.
    assertMotorCommand(-11000); // No taper when approaching the switch.
    assert(status().bottomContact == cascade_home::BottomContact::Open);
    fixture::bottomInput = 1;
    tick();
    assert(returnHomeActive());
    assertMotorCommand(-8000);
    assert(fixture::lastSample.logicalCommandMv == -8000);
    assert(fixture::lastSample.bottomContact == cascade_home::BottomContact::Pressed);
    for (int i = 1; i <= 19; ++i) {
        fixture::bottomInput = i == 5 ? 0 : 1; // Open/reclose cannot shift the deadline.
        updateDriverInputs({true, false, false});
        tick();
        assertMotorCommand(-8000);
    }
    tick(9);
    assertMotorCommand(-8000); // Still on 199 ms after first contact.
    tick(1);
    assert(!returnHomeActive());
    assert(status().returnHome.phase == Phase::Completed);
    assert(fixture::lastSample.driverHome == Phase::Completed);
    assert(fixture::lastSample.bottomContact == cascade_home::BottomContact::Pressed);
    assertStopped();
    assertBrake(pros::MotorBrake::hold);
    assert(openWrites() == 0);
    fixture::bottomInput = 0; // Bounce/release cannot restart a latched stop.
    at(8);
    assertStopped(); // Rebound after completion does not restart the motion.
    updateDriverInputs({true, false, false}, true);
    tick();
    assert(returnHomeActive());
    updateDriverInputs({true, true, false});
    tick();
    assert(status().returnHome.phase == Phase::Cancelled);
    assertMotorCommand(cascade_manual::driverVoltageMv);
    updateDriverInputs({true, false, false}, true);
    tick();
    assert(returnHomeActive());
    fixture::driver = false;
    tick();
    assert(!returnHomeActive());
    assertStopped();
}

void driverHomeFault(bool missingRotation) {
    boot();
    fixture::autonomous = false;
    fixture::driver = true;
    updateDriverInputs({true, false, false}, true);
    tick();
    assert(returnHomeActive());
    if (missingRotation) fixture::rotationConnected = false;
    else fixture::missingMotorPort = motorPorts[1];
    tick();
    assert(!returnHomeActive());
    assert(status().returnHome.phase == Phase::SensorFault);
    assertStopped();
}

void driverSwitch(std::string_view scenario) {
    const bool alreadyDown = scenario == "driver_switch_already_down";
    const bool openFault = scenario == "driver_switch_no_contact" || scenario == "driver_switch_timeout";
    boot(alreadyDown || openFault ? bottomHeightIn : 15.);
    fixture::autonomous = false;
    fixture::driver = true;
    if (alreadyDown) fixture::bottomInput = 1;
    updateDriverInputs({true, false, false}, true);
    tick();
    if (alreadyDown) {
        assert(status().returnHome.phase == Phase::Completed);
        assertStopped();
        return;
    }
    assert(returnHomeActive());
    Phase expected = Phase::BottomSwitchFault;
    if (scenario == "driver_switch_no_contact") {
        updateDriverInputs({true, false, false});
        at(bottomHeightIn - 1.3, 20);
    } else if (scenario == "driver_switch_timeout") {
        expected = Phase::TimedOut;
        for (int i = 0; i < 500; ++i) {
            updateDriverInputs({true, false, false});
            tick();
        }
    } else {
        fixture::bottomInput = scenario == "driver_switch_read_error" ? PROS_ERR : 1;
        tick();
    }
    assert(status().returnHome.phase == expected);
    assert(!returnHomeActive());
    assertStopped();
    updateDriverInputs({true, false, true});
    tick();
    if (fixture::bottomInput == 1) assertHalfMotorDown();
    else assertMotorCommand(-12000); // Open/unavailable H does not disable manual movement.
}

void driverSeatAbort(std::string_view scenario) {
    boot(bottomHeightIn + .2);
    fixture::autonomous = false;
    fixture::driver = true;
    updateDriverInputs({true, false, false}, true);
    tick();
    const auto feed = [](bool up = false) { updateDriverInputs({true, up, false}); tick(); };
    assertMotorCommand(-11000);
    if (scenario == "driver_seat_timeout")
        for (int i = 0; i < 490; ++i) feed(); // 4.9 s of the 5 s total limit elapsed.
    fixture::bottomInput = 1;
    feed();
    assertMotorCommand(-8000);
    if (scenario == "driver_seat_manual") {
        feed(true);
        assert(status().returnHome.phase == Phase::Cancelled);
        assertMotorCommand(12000);
        return;
    }
    if (scenario == "driver_seat_timeout") {
        for (int i = 0; i < 9; ++i) feed();
        assert(status().returnHome.phase == Phase::TimedOut);
    } else if (scenario == "driver_seat_disabled") {
        fixture::driver = false;
        tick();
        assert(status().returnHome.phase == Phase::Cancelled);
    } else {
        fixture::bottomInput = PROS_ERR;
        feed();
        assert(status().returnHome.phase == Phase::BottomSwitchFault);
    }
    assert(!returnHomeActive());
    assertStopped();
}

void driverMotorGroup() {
    boot();
    fixture::autonomous = false;
    fixture::driver = true;
    auto input = [](bool up, bool down) { updateDriverInputs({true, up, down}); tick(); };
    input(true, false);
    assertMotorCommand(12000); // P20 follows on the first tick, even at zero shaft speed.
    input(false, true);
    assertMotorCommand(-12000); // All three reverse together.
    assert(fixture::lastSample.commandMv == status().control.commandMv);
    input(false, false);
    assertStopped();
    fixture::rotationConnected = false;
    input(false, true);
    assertMotorCommand(-12000); // No motor needs P6 for manual movement.
    fixture::driver = false;
    tick();
    assertStopped();
}

void driverBottomManual() {
    boot(bottomHeightIn + .2);
    fixture::autonomous = false;
    fixture::driver = true;
    auto input = [](bool up, bool down) { updateDriverInputs({true, up, down}); tick(); };
    input(false, true);
    assertMotorCommand(-12000);
    fixture::bottomInput = 1;
    input(false, true);
    assertHalfMotorDown();
    assertBrake(pros::MotorBrake::hold);
    fixture::bottomInput = 0;
    input(false, true);
    assertHalfMotorDown(); // Don't reapply the full group if H bounces.
    input(true, true);
    assertStopped();
    input(false, true);
    assertHalfMotorDown(); // L2 was never released.
    input(false, false);
    assertStopped();
    input(false, true);
    assertMotorCommand(-12000);
    input(false, false);
    fixture::bottomInput = 1;
    input(false, true);
    assertHalfMotorDown(); // Also works if H is pressed before L2.
    input(true, false);
    assertMotorCommand(12000); // L1 is unchanged, including with H pressed.
    fixture::driver = false;
    tick();
    assertStopped();
}

void driverColorToggle() {
    using toggle_color::Color;
    using TogglePhase = toggle_color::Phase;
    boot(bottomHeightIn + 3.);
    fixture::autonomous = false;
    fixture::driver = true;
    auto feed = [](int samples = 1) {
        while (samples-- > 0) { updateDriverInputs({true, false, false}); tick(); }
    };
    assert(toggleOptical && fixture::opticalPort == 7);
    fixture::opticalInstalled = true;
    fixture::opticalHue = 26.;
    fixture::opticalSaturation = .24; // Faint orange-yellow can start a seek.
    AUTON_ALLIANCE_RED.store(false);
    fixture::opticalProximity = 150;
    feed(8);
    assert(status().toggleObserved == Color::Yellow); // Still visible for alignment.
    assertStopped(); // Exactly 150 cannot start a seek.
    fixture::opticalProximity = 151;
    feed(8);
    assert(status().bottomContact == cascade_home::BottomContact::Open);
    assert(status().togglePhase == TogglePhase::Seeking && status().toggleObserved == Color::Yellow);
    assert(status().toggleHueDeg == 26. && status().toggleSaturation == .24);
    assert(status().toggleProximity == 151);
    const std::array<int, 3> p20Only {0, 0, 12000};
    assert(status().control.commandMv == p20Only); // Starts with H open and the lift above bottom.
    fixture::bottomInput = 1;
    feed();
    assert(status().control.commandMv == p20Only);
    fixture::bottomInput = 0;
    feed();
    assert(status().control.commandMv == p20Only); // H release does not interrupt a color seek.
    fixture::opticalHue = 359.; // Wrong alliance (red wraps across 0).
    fixture::opticalSaturation = .9;
    feed(250); // Keep seeking beyond the former 1.8 s cutoff.
    assert(status().togglePhase == TogglePhase::Seeking);
    assert(status().control.commandMv == p20Only);
    fixture::opticalProximity = 150;
    feed(3); // One 30 ms optical polling interval, no grace period.
    assert(status().toggleProximity == 150);
    assertStopped();
    fixture::opticalProximity = 151;
    feed(8);
    assert(status().togglePhase == TogglePhase::Seeking);
    fixture::opticalHue = 220.;
    feed(4);
    assert(status().togglePhase == TogglePhase::Matched);
    assertStopped();
    feed(7);
    assertStopped(); // Blue already selected: do not keep rotating.
    AUTON_ALLIANCE_RED.store(true);
    feed(8);
    assert(status().togglePhase == TogglePhase::Seeking);
    updateDriverInputs({true, true, false});
    tick();
    assertMotorCommand(12000); // L1 preempts the selector.
    feed(8);
    assert(status().togglePhase == TogglePhase::Seeking);
    fixture::opticalInstalled = false;
    feed();
    assertStopped(); // Disconnection cuts output independently of the next poll.
    assert(!std::isfinite(status().toggleHueDeg) && status().toggleProximity == -1);
    fixture::opticalInstalled = true;
    feed(10);
    assert(status().togglePhase == TogglePhase::Seeking);
    fixture::driver = false;
    fixture::autonomous = true;
    feed(10);
    assertStopped(); // An optical read never starts motion in autonomous.
}

void colorClassification() {
    using namespace toggle_color;
    const Config config;
    assert(classify(359, .9, 151, config) == Color::Red);
    assert(classify(346, .50, 151, config) == Color::Red);
    assert(classify(310, .50, 151, config) == Color::Red);
    assert(classify(309, .90, 151, config) == Color::Unknown);
    assert(classify(14, .50, 151, config) == Color::Red);
    assert(classify(0, .49, 151, config) == Color::Unknown);
    assert(classify(220, .9, 151, config) == Color::Blue);
    assert(classify(220, .34, 151, config) == Color::Unknown);
    assert(classify(55, .9, 151, config) == Color::Yellow);
    assert(classify(15, .90, 151, config) == Color::Yellow); // Formerly red.
    assert(classify(30, .20, 151, config) == Color::Yellow);
    assert(classify(85, .20, 151, config) == Color::Yellow);
    assert(classify(55, .19, 151, config) == Color::Unknown);
    assert(classify(55, .90, 59, config) == Color::Unknown);
    assert(classify(90, .9, 151, config) == Color::Unknown);
    assert(classify(0, .1, 151, config) == Color::Unknown);
    assert(classify(220, .9, 1, config) == Color::Unknown);
    assert(!validReading(PROS_ERR_F, .9, 151));
    assert(toggle_view::rgb(0, 1) == 0xff0000);
    assert(toggle_view::rgb(60, 1) == 0xffff00);
    assert(toggle_view::rgb(240, 1) == 0x0000ff);
    assert(toggle_view::rgb(55, 0) == 0xffffff);
    const auto red = toggle_view::marker(0, 1);
    assert(red.x == toggle_view::wheelCenter && red.y == toggle_view::wheelCenter - toggle_view::wheelRadius);
    assert(toggle_view::marker(PROS_ERR_F, .9).x == -1);
    toggle_view::Wheel wheel;
    toggle_view::paint(wheel, 0);
    assert(wheel.front() == 0 && wheel[red.y * toggle_view::wheelSize + red.x] == 0xff0000);
    toggle_color::Controller c(config);
    assert(c.update(true, Color::Red, true, true, Color::Yellow, true) == 0);
    assert(c.update(true, Color::Red, true, false, Color::Yellow, true) == 0);
    assert(c.update(true, Color::Red, true, true, Color::Yellow, true) == -12000);
    assert(c.update(true, Color::Red, true, true, Color::Unknown, true) == -12000);
    assert(c.update(true, Color::Red, true, true, Color::Unknown, false) == 0);
    assert(c.phase() == toggle_color::Phase::Waiting);
    assert(c.update(true, Color::Red, true, true, Color::Blue, true) == 0);
    assert(c.update(true, Color::Red, true, true, Color::Blue, true) == -12000);
    assert(c.update(true, Color::Red, true, true, Color::Red, true) == 0);
    assert(c.phase() == toggle_color::Phase::Matched);
}
}

int main(int argc, char** argv) {
    assert(argc == 2);
    const std::string_view scenario = argv[1];
    if (scenario == "profile") profile();
    else if (scenario == "strict_threshold") strictThreshold();
    else if (scenario == "already_below") alreadyBelow();
    else if (scenario == "at_bottom") bottom(bottomHeightIn);
    else if (scenario == "below_bottom") bottom(bottomHeightIn - 0.8);
    else if (scenario == "quick_profile") quickProfile();
    else if (scenario == "quick_floor") quickFloor();
    else if (scenario == "final_sample") finalSample();
    else if (scenario == "validation") validation();
    else if (scenario == "direct_close") directClose();
    else if (scenario == "cancel") cancel();
    else if (scenario == "cancel_restart") cancelRestart();
    else if (scenario == "cancel_restart_active") cancelRestart(true);
    else if (scenario == "queued_stop") queuedStop();
    else if (scenario == "ack_then_stop") acknowledgedRelease(false);
    else if (scenario == "ack_then_replace") acknowledgedRelease(true);
    else if (scenario == "replace_pending") replace(true);
    else if (scenario == "replace_running") replace(false);
    else if (scenario == "replaced_waiter") replacedWaiter();
    else if (scenario == "timeout") timeout();
    else if (scenario == "disconnect" || scenario == "invalid_read" || scenario == "discontinuity") sensorFault(scenario);
    else if (scenario == "disabled") disabled();
    else if (scenario == "driver_b") driverB();
    else if (scenario == "waits") waits();
    else if (scenario == "stalled_sampler") stalledSampler();
    else if (scenario == "legacy_voltage") legacyVoltage();
    else if (scenario == "legacy_below_floor") legacyBelowFloor();
    else if (scenario == "driver_b_home") driverHomeButton();
    else if (scenario == "driver_b_home_rotation_fault") driverHomeFault(true);
    else if (scenario == "driver_b_home_motor_fault") driverHomeFault(false);
    else if (scenario.starts_with("driver_switch_")) driverSwitch(scenario);
    else if (scenario.starts_with("driver_seat_")) driverSeatAbort(scenario);
    else if (scenario == "driver_motor_group") driverMotorGroup();
    else if (scenario == "driver_bottom_manual") driverBottomManual();
    else if (scenario == "driver_color_toggle") driverColorToggle();
    else if (scenario == "color_classification") colorClassification();
    else assert(false && "Unknown scenario");
    std::printf("Cascade sampler + actual estimator/claw: %s: PASS\n", argv[1]);
}

