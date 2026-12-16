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
#include "subsystems/claw.hpp"

#define PROS_ERR (std::numeric_limits<std::int32_t>::max())
#define PROS_ERR_F (std::numeric_limits<double>::infinity())
#define TIMEOUT_MAX (std::numeric_limits<std::uint32_t>::max())

namespace fixture {
inline bool autonomous = true, driver = false;
inline bool rotationConnected = true, rotationValid = true;
inline int missingMotorPort = 0;
inline std::int32_t rotationPosition = 0;
inline unsigned rotationResets = 0;
inline std::function<void()> delayHook;
inline unsigned delays = 0;
inline cascade_capture::Sample lastSample;
}

namespace pros {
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
void assertCommand(int logicalVoltage) {
    assert(status().autonomousHeight.commandMv == logicalVoltage);
    assertMotorCommand(logicalVoltage);
}
void assertStopped() {
    for (const auto& motor : cascade_bringup::motors) assert(motor.voltage == 0);
}
void assertBrake(pros::MotorBrake mode) {
    for (const auto& motor : cascade_bringup::motors) {
        assert(motor.mode == mode && motor.modeAtOutput == mode);
    }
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

void driverY() {
    boot(15);
    fixture::autonomous = false;
    fixture::driver = true;
    manualClaw.beginDriverControl(false);
    updateDriverInputs({true, false, false}, true);
    tick();
    assert(returnHomeActive());
    assert(status().returnHome.commandMv == -10200); // 8.5 in of error; not fixed at 12 V.
    assertMotorCommand(-10200);
    assertBrake(pros::MotorBrake::hold);
    assert(fixture::lastSample.driverHome == Phase::Running);
    assert(fixture::lastSample.logicalCommandMv == -10200);
    updateDriverInputs({true, false, false});
    at(8, 30);
    updateDriverInputs({true, false, false});
    fixture::rotationPosition = 20000; // +200°, inside the old false-bottom plateau.
    tick();
    assert(status().encoder.heightIn > bottomHeightIn + returnHomeConfig.toleranceIn);
    assert(returnHomeActive());
    updateDriverInputs({true, false, false});
    fixture::rotationPosition = 4000; // +40° was inside the previous band; now it is outside.
    tick();
    assert(returnHomeActive());
    updateDriverInputs({true, false, false});
    at(bottomHeightIn + 0.2);
    assert(!returnHomeActive());
    assert(status().returnHome.phase == Phase::Completed);
    assert(fixture::lastSample.driverHome == Phase::Completed);
    assertStopped();
    assertBrake(pros::MotorBrake::hold);
    assert(openWrites() == 0);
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

void driverYFault(bool missingRotation) {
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
    else if (scenario == "driver_y") driverY();
    else if (scenario == "driver_y_rotation_fault") driverYFault(true);
    else if (scenario == "driver_y_motor_fault") driverYFault(false);
    else assert(false && "Unknown scenario");
    std::printf("Cascade sampler + actual estimator/claw: %s: PASS\n", argv[1]);
}

