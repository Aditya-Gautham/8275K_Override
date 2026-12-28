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
    inline static std::array<Motor*,22> ports{};
    Motor(int port, MotorGears) { ports.at(port) = this; }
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
    static inline void (*sampler)(void*) = nullptr;
    static inline void* context = nullptr;
    Task(void (*sample)(void*), void* owner, const char*) { sampler = sample; context = owner; }
    struct EndOfTick {};
    static void tick() {
        assert(sampler);
        try { sampler(context); } catch (const EndOfTick&) {}
    }
    static void delay_until(std::uint32_t*, std::uint32_t) { throw EndOfTick{}; }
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

#include "active_toggle_under_test.inc"
#include "cascade_adapter_under_test.inc"

namespace robot {
// Exercise the sampler handoff used by the production Superstructure.
class Superstructure {
  public:
    static bool score(subsystems::Cascade& lift, uint32_t timeout, subsystems::LowerToBottomOptions options) {
        return lift.startScoringDescent(timeout, options, 41);
    }
    static std::optional<uint32_t> release(subsystems::Cascade& lift) {
        return lift.consumeClawRelease();
    }
};
}

namespace {
using namespace robot::subsystems::cascade_config;
using robot::subsystems::Cascade;
Cascade cascade;
using cascade_home::Phase;
robot::subsystems::ActiveToggle testToggle;
pros::Motor& motor(unsigned i) { return *pros::Motor::ports.at(motorPorts.at(i)); }

void pump() {
    pros::Task::tick();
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
    cascade.initialize(testToggle);
    tick(); // The adapter resets P6 first, then references its next sample.
    assert(cascade.status().encoder.referenceValid);
    at(height, 50); // Stay below the real estimator's discontinuity limit.
    assert(cascade.status().encoder.heightValid);
    assert(std::fabs(cascade.status().encoder.heightIn - height) < 0.001);
    assert(fixture::rotationResets == 1);
    pros::adi::valveWrites.clear();
    for (unsigned i = 0; i < 3; ++i) motor(i).outputs.clear();
}
void assertMotorCommand(int logicalVoltage) {
    const auto state = cascade.status();
    for (unsigned i = 0; i < 3; ++i) {
        const int expected = initialReversals[i] ? -logicalVoltage : logicalVoltage;
        assert(state.control.commandMv[i] == expected);
        assert(motor(i).voltage == expected);
    }
}
void assertHalfMotorDown() {
    const std::array<int, 3> expected {0, 0, 12000}; // P20 reverses the logical down command.
    assert(cascade.status().control.commandMv == expected);
    assert(fixture::lastSample.commandMv == expected);
    assert(fixture::lastSample.logicalCommandMv == -12000);
    for (unsigned i = 0; i < 3; ++i) assert(motor(i).voltage == expected[i]);
}
void assertCommand(int logicalVoltage) {
    assert(cascade.status().autonomousHeight.commandMv == logicalVoltage);
    assertMotorCommand(logicalVoltage);
}
void assertStopped() {
    for (unsigned i = 0; i < 3; ++i) assert(motor(i).voltage == 0);
}
void assertBrake(pros::MotorBrake mode) {
    for (unsigned i = 0; i < 3; ++i) assert(motor(i).mode == mode && motor(i).modeAtOutput == mode);
}
void scoringRelease(std::string_view scenario) {
    using robot::Superstructure;
    boot(scenario == "scoring_release_at_bottom" ? bottomHeightIn : 20);
    if (scenario == "scoring_release_at_bottom") {
        fixture::bottomInput = 1;
        assert(Superstructure::score(cascade, 2000, {.openClawBelowIn = 14}));
        tick();
        assert(cascade.status().autonomousHeight.phase == Phase::Completed);
        assert(!Superstructure::release(cascade));
        return;
    }
    assert(!Superstructure::score(cascade, 2000, {.openClawBelowIn = bottomHeightIn}));
    assert(!Superstructure::score(cascade, 2000, {.openClawBelowIn = 14, .maxVoltage = 0}));
    if (scenario == "scoring_release_driver") {
        fixture::autonomous = false;
        fixture::driver = true;
        assert(!Superstructure::score(cascade, 2000, {.openClawBelowIn = 14}));
        tick();
        assertStopped();
        assert(!Superstructure::release(cascade));
        return;
    }
    const auto start = pros::millis();
    const auto timeout = scenario == "scoring_release_timeout" ? 70u :
                         scenario == "scoring_release_expired" ? 120u : 2000u;
    assert(Superstructure::score(cascade, timeout,
                                 {.openClawBelowIn = 14}));
    assert(pros::millis() == start && !Superstructure::release(cascade)); // Nonblocking publish.
    tick();
    assertCommand(-7000);
    at(15, 50);
    assert(!Superstructure::release(cascade));
    if (scenario == "scoring_release_sensor_fault") fixture::rotationConnected = false;
    at(13.5, 50);
    if (scenario == "scoring_release_timeout" || scenario == "scoring_release_sensor_fault") {
        assertStopped();
        assert(!Superstructure::release(cascade));
        return;
    }
    if (scenario == "scoring_release_replacement") assert(cascade.returnToBottom8V());
    if (scenario == "scoring_release_cancel") cascade.stop();
    if (scenario == "scoring_release_disable") fixture::autonomous = false;
    if (scenario == "scoring_release_expired") pros::c::nowMs += 30; // Output task was delayed past the deadline.
    if (scenario == "scoring_release_seated") {
        fixture::bottomInput = 1;
        at(bottomHeightIn, 50);
    }
    const auto due = Superstructure::release(cascade);
    if (scenario != "scoring_release_once") {
        assert(!due);
        tick();
        assert(!Superstructure::release(cascade));
        return;
    }
    assert(due && *due == 41);
    assertCommand(-7000); // Opening does not terminate the lift.
    at(10, 50);
    assert(!Superstructure::release(cascade));
    fixture::bottomInput = 1;
    at(bottomHeightIn, 50);
    assertCommand(-7000);
    tick(200);
    assertStopped();
    assert(cascade.status().autonomousHeight.phase == Phase::Completed);
    assert(!Superstructure::release(cascade));
}
void pidRaise() {
    boot(19);
    assert(cascade.moveToHeight(20));
    tick();
    assertCommand(2500); // 1-in error at 2500 mV/in, with zero starting velocity.
    at(19.2, 20);
    const int slowed = cascade.status().autonomousHeight.commandMv;
    assert(slowed >= 0 && slowed < 2500); // Damping cannot reverse the lift.
    assertMotorCommand(slowed);
    at(19.8);
    assertStopped();
    assert(cascade.waitForHeight() && cascade.status().autonomousHeight.phase == Phase::Completed);
    assertBrake(pros::MotorBrake::hold);
}

void raiseOptions() {
    boot();
    assert(cascade.moveToHeight(30, 1500, {.minVoltage = 2, .maxVoltage = 6}));
    tick();
    assertCommand(6000);
    assert(!cascade.moveToHeight(30, 1500, {.minVoltage = 6, .maxVoltage = 2}));
    assert(!cascade.returnToBottom(0)); // Invalid requests preserve the accepted raise.
    tick();
    assertCommand(6000);
    assert(cascade.moveToHeight(20.75, 1500, {.minVoltage = 2, .maxVoltage = 6}));
    tick();
    assertCommand(2000);
    assert(cascade.moveToHeight(30, 1500, {.maxVoltage = 9}));
    tick();
    assertCommand(9000);
    assert(cascade.moveToHeight(21, 1500, {.maxVoltage = 9})); // A ceiling doesn't force constant voltage.
    tick();
    assertCommand(2500);
    assert(cascade.moveToHeight(31));
    tick();
    assertCommand(12000);
    assert(cascade.moveToHeight(21, 1500, {.maxVoltage = 0}));
    tick();
    assertCommand(0);
    assert(cascade.status().autonomousHeight.active());
}

void rejectLowerTarget() {
    boot();
    assert(cascade.moveToHeight(15));
    tick();
    assert(cascade.status().autonomousHeight.phase == Phase::WrongDirection);
    assertStopped();
    assert(!cascade.waitForHeight());
    assert(cascade.moveToHeight(3)); // Targets below bottom are still clamped, never driven down.
    tick();
    assert(cascade.status().autonomousTargetIn == bottomHeightIn);
    assert(cascade.status().autonomousHeight.phase == Phase::WrongDirection);
    assertStopped();
}

void autonomousBottom(std::string_view scenario) {
    const bool seated = scenario == "auton_bottom_seated";
    const bool sixVolts = scenario == "auton_bottom_six_volts";
    const bool eightVolts = scenario == "auton_bottom_reduced_voltage";
    const int downCommand = sixVolts ? -6000 : eightVolts ? -8000 : -11000;
    const int seatCommand = sixVolts ? -6000 : -8000;
    boot(seated ? bottomHeightIn : 20);
    if (scenario == "auton_bottom_reject_driver") {
        fixture::autonomous = false;
        fixture::driver = true;
        assert(!cascade.returnToBottom());
        tick();
        assertStopped();
        return;
    }
    if (seated) {
        fixture::bottomInput = 1;
        assert(cascade.returnToBottom());
        tick();
        assertStopped();
        assert(cascade.waitForHeight());
        return;
    }
    if (scenario == "auton_bottom_wait") {
        unsigned samples = 0;
        fixture::delayHook = [&] {
            ++samples;
            if (samples >= 2 && samples <= 8) setHeight(20 - 2.0 * (samples - 1));
            if (samples == 8) fixture::bottomInput = 1;
            pump();
        };
        assert(cascade.returnToBottom() && cascade.waitForHeight());
        assert(samples == 28 && cascade.status().autonomousHeight.phase == Phase::Completed);
        assertStopped();
        return;
    }
    if (sixVolts) assert(cascade.returnToBottom6V());
    else if (eightVolts) assert(cascade.returnToBottom8V());
    else assert(cascade.returnToBottom(scenario == "auton_bottom_timeout" ? 100 : 5000));
    tick();
    assert(cascade.status().autonomousReturningToBottom);
    assertCommand(downCommand);
    assertBrake(pros::MotorBrake::hold);
    if (scenario == "auton_bottom_timeout") {
        tick(99);
        assertCommand(-11000);
        tick(1);
        assert(cascade.status().autonomousHeight.phase == Phase::TimedOut);
    } else if (scenario == "auton_bottom_switch_fault") {
        fixture::bottomInput = PROS_ERR;
        tick();
        assert(cascade.status().autonomousHeight.phase == Phase::BottomSwitchFault);
    } else if (scenario == "auton_bottom_motor_fault") {
        fixture::missingMotorPort = motorPorts[0];
        tick();
        assert(cascade.status().autonomousHeight.phase == Phase::SensorFault);
    } else if (scenario == "auton_bottom_disable") {
        fixture::autonomous = false;
        tick();
        assert(cascade.status().autonomousHeight.phase == Phase::Cancelled);
    } else if (scenario == "auton_bottom_replacement") {
        assert(cascade.moveToHeight(27));
        tick();
        assertCommand(12000);
        assert(!cascade.status().autonomousReturningToBottom);
        cascade.stop();
        tick();
    } else {
        at(14, 50);
        at(8, 50);
        assertCommand(downCommand);
        fixture::bottomInput = 1;
        at(bottomHeightIn, 50);
        assertCommand(seatCommand);
        fixture::bottomInput = 0; // Switch bounce cannot extend the seat pulse.
        tick(199);
        assertCommand(seatCommand);
        tick(1);
        assert(cascade.status().autonomousHeight.phase == Phase::Completed);
        assert(cascade.waitForHeight());
        assertBrake(pros::MotorBrake::hold);
    }
    assertStopped();
    if (sixVolts || eightVolts) {
        at(20, 50); // Allow the fake encoder to traverse 14 inches without a discontinuity.
        assert(cascade.returnToBottom());
        tick();
        assertCommand(-11000); // The reduced limit belongs only to its own request.
        cascade.stop();
        tick();
        assertStopped();
    }
    assert(pros::adi::valveWrites.empty());
}

void driverHomeButton() {
    boot(15);
    fixture::autonomous = false;
    fixture::driver = true;
    cascade.updateDriverInputs({true, false, false}, true);
    tick();
    assert(cascade.returnHomeActive());
    assert(cascade.status().returnHome.commandMv == -11000);
    assertMotorCommand(-11000);
    assertBrake(pros::MotorBrake::hold);
    assert(fixture::lastSample.driverHome == Phase::Running);
    assert(fixture::lastSample.logicalCommandMv == -11000);
    assert(!cascade.consumeDriverHomeContact());
    cascade.updateDriverInputs({true, false, false});
    at(8, 30);
    cascade.updateDriverInputs({true, false, false});
    fixture::rotationPosition = 20000; // +200°, inside the old false-bottom plateau.
    tick();
    assert(cascade.returnHomeActive());
    assertMotorCommand(-11000);
    cascade.updateDriverInputs({true, false, false});
    fixture::rotationPosition = 4000; // +40° was inside the previous band; now it is outside.
    tick();
    assert(cascade.returnHomeActive());
    cascade.updateDriverInputs({true, false, false});
    at(bottomHeightIn + 0.2);
    assert(cascade.returnHomeActive()); // The old encoder stop band is no longer completion.
    assertMotorCommand(-11000); // No taper when approaching the switch.
    assert(cascade.status().bottomContact == cascade_home::BottomContact::Open);
    assert(!cascade.consumeDriverHomeContact()); // Encoder alone cannot trigger the claw.
    fixture::bottomInput = 1;
    tick();
    assert(cascade.returnHomeActive());
    assertMotorCommand(-8000);
    assert(fixture::lastSample.logicalCommandMv == -8000);
    assert(fixture::lastSample.bottomContact == cascade_home::BottomContact::Pressed);
    assert(cascade.consumeDriverHomeContact()); // First valid press, before seating finishes.
    assert(!cascade.consumeDriverHomeContact()); // Exactly once.
    for (int i = 1; i <= 19; ++i) {
        fixture::bottomInput = i == 5 ? 0 : 1; // Open/reclose cannot shift the deadline.
        cascade.updateDriverInputs({true, false, false});
        tick();
        assertMotorCommand(-8000);
        assert(!cascade.consumeDriverHomeContact()); // Bounce cannot generate another request.
    }
    tick(9);
    assertMotorCommand(-8000); // Still on 199 ms after first contact.
    tick(1);
    assert(!cascade.returnHomeActive());
    assert(cascade.status().returnHome.phase == Phase::Completed);
    assert(!cascade.consumeDriverHomeContact());
    assert(fixture::lastSample.driverHome == Phase::Completed);
    assert(fixture::lastSample.bottomContact == cascade_home::BottomContact::Pressed);
    assertStopped();
    assertBrake(pros::MotorBrake::hold);
    assert(pros::adi::valveWrites.empty());
    cascade.updateDriverInputs({true, false, false}, true);
    tick();
    assertStopped();
    assert(cascade.consumeDriverHomeContact()); // A fresh B press still requests matchload without driving the lift.
    assert(!cascade.consumeDriverHomeContact());
    fixture::bottomInput = 0; // Bounce/release cannot restart a latched stop.
    at(8);
    assertStopped(); // Rebound after completion does not restart the motion.
    cascade.updateDriverInputs({true, false, false}, true);
    tick();
    assert(cascade.returnHomeActive());
    cascade.updateDriverInputs({true, true, false});
    tick();
    assert(cascade.status().returnHome.phase == Phase::Cancelled);
    assertMotorCommand(cascade_manual::driverVoltageMv);
    cascade.updateDriverInputs({true, false, false}, true);
    tick();
    assert(cascade.returnHomeActive());
    fixture::driver = false;
    tick();
    assert(!cascade.returnHomeActive());
    assertStopped();
}

void driverIntakeLift() {
    boot(bottomHeightIn);
    constexpr double captureHeightIn = 10;
    const cascade_manual::DriverInputs neutral {true, false, false};
    assert(!cascade.moveToHeightInDriver(captureHeightIn)); // Cannot start in autonomous.
    fixture::autonomous = false;
    fixture::driver = true;
    cascade.updateDriverInputs(neutral);
    assert(!cascade.moveToHeight(captureHeightIn)); // Match API remains autonomous-only.
    assert(cascade.moveToHeightInDriver(captureHeightIn));
    tick();
    const int initial = cascade.status().driverHeight.commandMv;
    assert(cascade.status().driverHeight.phase == Phase::Running && initial > 0 && initial < 12000);
    assertMotorCommand(initial);
    cascade.updateDriverInputs(neutral);
    at(captureHeightIn, 30);
    assert(cascade.status().driverHeight.phase == Phase::Completed);
    assertStopped();
    cascade.updateDriverInputs(neutral);
    at(captureHeightIn + 1);
    assert(cascade.moveToHeightInDriver(captureHeightIn));
    tick();
    assert(cascade.status().driverHeight.phase == Phase::WrongDirection);
    assertStopped();

    auto begin = [&] {
        cascade.updateDriverInputs(neutral);
        at(7, 30);
        assert(cascade.moveToHeightInDriver(captureHeightIn));
        tick();
        assert(cascade.status().driverHeight.phase == Phase::Running);
    };
    begin();
    cascade.updateDriverInputs({true, true, false});
    tick();
    assert(cascade.status().driverHeight.phase == Phase::Cancelled);
    assertMotorCommand(12000); // L1 takes priority on the next sampler update.
    cascade.updateDriverInputs(neutral);
    tick();
    assertStopped(); // No resume after manual takeover.

    begin();
    cascade.updateDriverInputs(neutral, true);
    tick();
    assert(cascade.status().driverHeight.phase == Phase::Cancelled);
    assert(cascade.returnHomeActive() && !cascade.moveToHeightInDriver(captureHeightIn));
    assertMotorCommand(-11000);
    cascade.stop();
    tick();

    begin();
    cascade.updateDriverInputs({false, false, false});
    tick();
    assert(cascade.status().driverHeight.phase == Phase::Cancelled);
    assertStopped();
    begin();
    fixture::driver = false;
    tick();
    assertStopped();
    assert(cascade.status().driverHeight.phase == Phase::Cancelled);
    fixture::driver = true;
    cascade.updateDriverInputs(neutral);
    tick();
    assertStopped();

    begin();
    for (unsigned tickCount = 0; tickCount < 150; ++tickCount) {
        cascade.updateDriverInputs(neutral);
        tick();
    }
    assert(cascade.status().driverHeight.phase == Phase::TimedOut);
    assertStopped();

    // Loss of the encoder reference is sticky until a real bottom reference
    // is established again. Run this after the other cases.
    begin();
    fixture::rotationValid = false;
    tick();
    assert(cascade.status().driverHeight.phase == Phase::SensorFault);
    assertStopped();
    fixture::rotationValid = true;
    cascade.updateDriverInputs(neutral);
    tick();
    assert(!cascade.status().encoder.referenceValid);
    assertStopped();
}

void autonomousIntakeLift() {
    fixture::opticalInstalled = true;
    boot(bottomHeightIn);
    assert(cascade.moveToCarryHeightInAutonomous(cascade.captureLiftGeneration()));
    assertStopped(); // Public request only queues; the sampler owns output.
    tick();
    const auto assist = cascade.status().autonomousIntakeHeight;
    assert(assist.active() && assist.commandMv > 0 && assist.commandMv < 12000);
    assertMotorCommand(assist.commandMv);
    assert(!cascade.heightMotionHealthy()); // Assist does not masquerade as a route lift job.
    at(8, 30);
    assert(cascade.status().autonomousIntakeHeight.phase == Phase::Running); // Old target no longer completes it.
    at(10, 30);
    assert(cascade.status().autonomousIntakeHeight.phase == Phase::Completed);
    assertStopped();
    at(intakeCarryHeightIn + 1);
    assert(cascade.moveToCarryHeightInAutonomous(cascade.captureLiftGeneration()));
    tick();
    assert(cascade.status().autonomousIntakeHeight.phase == Phase::WrongDirection);
    assertStopped();

    at(bottomHeightIn + 1, 30); // Still below the carry target.
    assert(cascade.moveToCarryHeightInAutonomous(cascade.captureLiftGeneration()));
    assert(cascade.moveToHeight(20)); // Explicit request wins even before either is sampled.
    assert(!cascade.moveToCarryHeightInAutonomous(cascade.captureLiftGeneration()));
    tick();
    assert(cascade.status().autonomousTargetIn == 20);
    assert(!cascade.status().autonomousIntakeHeight.active());
    assert(!cascade.moveToCarryHeightInAutonomous(cascade.captureLiftGeneration()));
    cascade.stop();
    tick();

    assert(cascade.moveToCarryHeightInAutonomous(cascade.captureLiftGeneration()));
    tick();
    assert(cascade.status().autonomousIntakeHeight.active());
    assert(cascade.returnToBottom());
    tick();
    assert(!cascade.status().autonomousIntakeHeight.active());
    assert(cascade.status().autonomousReturningToBottom);
    assertMotorCommand(-11000);
    cascade.stop();
    tick();

    assert(cascade.moveToCarryHeightInAutonomous(cascade.captureLiftGeneration()));
    tick();
    assert(cascade.status().autonomousIntakeHeight.active());
    fixture::opticalProximity = 151;
    fixture::opticalHue = 55; // Never reaches target; preserve the alignment timeout.
    bool togglePowered = false;
    fixture::delayHook = [&] {
        assert(!cascade.moveToCarryHeightInAutonomous(cascade.captureLiftGeneration()));
        pump();
        assert(!cascade.status().autonomousIntakeHeight.active());
        assert(motor(0).voltage == 0 && motor(1).voltage == 0); // P20 only.
        togglePowered |= motor(halfMotorIndex).voltage != 0;
    };
    const auto alignment = testToggle.alignToAlliance(200);
    fixture::delayHook = {};
    assert(alignment == robot::subsystems::ActiveToggle::Result::TimedOut);
    assert(togglePowered);
    tick();
    assertStopped(); // No restart after optical ownership.

    const auto old = cascade.captureLiftGeneration();
    assert(cascade.moveToCarryHeightInAutonomous(old));
    cascade.stop();
    assert(!cascade.moveToCarryHeightInAutonomous(old));
    tick();
    assertStopped();
    assert(cascade.moveToCarryHeightInAutonomous(cascade.captureLiftGeneration()));
    tick();
    assert(cascade.status().autonomousIntakeHeight.active());
    fixture::autonomous = false;
    tick();
    assertStopped();
    fixture::driver = true;
    assert(!cascade.moveToCarryHeightInAutonomous(cascade.captureLiftGeneration()));
}

void driverHomeFault(bool missingRotation) {
    boot();
    fixture::autonomous = false;
    fixture::driver = true;
    cascade.updateDriverInputs({true, false, false}, true);
    tick();
    assert(cascade.returnHomeActive());
    if (missingRotation) fixture::rotationConnected = false;
    else fixture::missingMotorPort = motorPorts[1];
    tick();
    assert(!cascade.returnHomeActive());
    assert(cascade.status().returnHome.phase == Phase::SensorFault);
    assertStopped();
}

void driverSwitch(std::string_view scenario) {
    const bool alreadyDown = scenario == "driver_switch_already_down";
    const bool openFault = scenario == "driver_switch_no_contact" || scenario == "driver_switch_timeout";
    boot(alreadyDown || openFault ? bottomHeightIn : 15.);
    fixture::autonomous = false;
    fixture::driver = true;
    if (alreadyDown) {
        fixture::bottomInput = 1;
        for (int attempt = 0; attempt < 3; ++attempt) {
            cascade.updateDriverInputs({true, false, false}, true);
            tick();
            assert(cascade.status().returnHome.phase == Phase::Completed);
            assert(cascade.consumeDriverHomeContact());
            assert(!cascade.consumeDriverHomeContact());
            assertStopped();
            cascade.updateDriverInputs({true, false, false});
            tick();
            assert(!cascade.consumeDriverHomeContact());
        }
        return;
    }
    cascade.updateDriverInputs({true, false, false}, true);
    tick();
    assert(cascade.returnHomeActive());
    Phase expected = Phase::BottomSwitchFault;
    if (scenario == "driver_switch_no_contact") {
        cascade.updateDriverInputs({true, false, false});
        at(bottomHeightIn - 1.3, 20);
    } else if (scenario == "driver_switch_timeout") {
        expected = Phase::TimedOut;
        for (int i = 0; i < 500; ++i) {
            cascade.updateDriverInputs({true, false, false});
            tick();
        }
    } else {
        fixture::bottomInput = scenario == "driver_switch_read_error" ? PROS_ERR : 1;
        tick();
    }
    assert(cascade.status().returnHome.phase == expected);
    assert(!cascade.returnHomeActive());
    assert(!cascade.consumeDriverHomeContact());
    assertStopped();
    cascade.updateDriverInputs({true, false, true});
    tick();
    if (fixture::bottomInput == 1) assertHalfMotorDown();
    else assertMotorCommand(-12000); // Open/unavailable H does not disable manual movement.
    assert(!cascade.consumeDriverHomeContact()); // Standalone L2 is not the B macro.
}

void driverSeatAbort(std::string_view scenario) {
    boot(bottomHeightIn + .2);
    fixture::autonomous = false;
    fixture::driver = true;
    cascade.updateDriverInputs({true, false, false}, true);
    tick();
    const auto feed = [](bool up = false) { cascade.updateDriverInputs({true, up, false}); tick(); };
    assertMotorCommand(-11000);
    if (scenario == "driver_seat_timeout")
        for (int i = 0; i < 490; ++i) feed(); // 4.9 s of the 5 s total limit elapsed.
    fixture::bottomInput = 1;
    feed();
    assertMotorCommand(-8000);
    if (scenario == "driver_seat_manual") {
        feed(true);
        assert(cascade.status().returnHome.phase == Phase::Cancelled);
        assert(!cascade.consumeDriverHomeContact()); // A manual override discards an unconsumed event.
        assertMotorCommand(12000);
        return;
    }
    if (scenario == "driver_seat_timeout") {
        for (int i = 0; i < 9; ++i) feed();
        assert(cascade.status().returnHome.phase == Phase::TimedOut);
    } else if (scenario == "driver_seat_disabled") {
        fixture::driver = false;
        tick();
        assert(cascade.status().returnHome.phase == Phase::Cancelled);
        assert(!cascade.consumeDriverHomeContact()); // Must never fire in a different mode.
    } else {
        fixture::bottomInput = PROS_ERR;
        feed();
        assert(cascade.status().returnHome.phase == Phase::BottomSwitchFault);
    }
    assert(!cascade.returnHomeActive());
    assertStopped();
}

void driverMotorGroup() {
    boot();
    fixture::autonomous = false;
    fixture::driver = true;
    auto input = [](bool up, bool down) { cascade.updateDriverInputs({true, up, down}); tick(); };
    input(true, false);
    assertMotorCommand(12000); // P20 follows on the first tick, even at zero shaft speed.
    input(false, true);
    assertMotorCommand(-12000); // All three reverse together.
    assert(fixture::lastSample.commandMv == cascade.status().control.commandMv);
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
    auto input = [](bool up, bool down) { cascade.updateDriverInputs({true, up, down}); tick(); };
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
        while (samples-- > 0) { cascade.updateDriverInputs({true, false, false}); tick(); }
    };
    assert(fixture::opticalPort == 7);
    fixture::opticalInstalled = true;
    fixture::opticalHue = 26.;
    fixture::opticalSaturation = .24; // Faint orange-yellow can start a seek.
    AUTON_ALLIANCE_RED.store(false);
    fixture::opticalProximity = 150;
    feed(8);
    assert(testToggle.status().observed == Color::Yellow); // Still visible for alignment.
    assertStopped(); // Exactly 150 cannot start a seek.
    fixture::opticalProximity = 151;
    feed(8);
    assert(cascade.status().bottomContact == cascade_home::BottomContact::Open);
    assert(testToggle.status().phase == TogglePhase::Seeking && testToggle.status().observed == Color::Yellow);
    assert(testToggle.status().hueDeg == 26. && testToggle.status().saturation == .24);
    assert(testToggle.status().proximity == 151);
    const std::array<int, 3> p20Only {0, 0, 12000};
    assert(cascade.status().control.commandMv == p20Only); // Starts with H open and the lift above bottom.
    fixture::bottomInput = 1;
    feed();
    assert(cascade.status().control.commandMv == p20Only);
    fixture::bottomInput = 0;
    feed();
    assert(cascade.status().control.commandMv == p20Only); // H release does not interrupt a color seek.
    fixture::opticalHue = 359.; // Wrong alliance (red wraps across 0).
    fixture::opticalSaturation = .9;
    feed(250); // Keep seeking beyond the former 1.8 s cutoff.
    assert(testToggle.status().phase == TogglePhase::Seeking);
    assert(cascade.status().control.commandMv == p20Only);
    fixture::opticalProximity = 150;
    feed(3); // One 30 ms optical polling interval, no grace period.
    assert(testToggle.status().proximity == 150);
    assertStopped();
    fixture::opticalProximity = 151;
    feed(8);
    assert(testToggle.status().phase == TogglePhase::Seeking);
    fixture::opticalHue = 220.;
    feed(4);
    assert(testToggle.status().phase == TogglePhase::Matched);
    assertStopped();
    feed(7);
    assertStopped(); // Blue already selected: do not keep rotating.
    AUTON_ALLIANCE_RED.store(true);
    feed(8);
    assert(testToggle.status().phase == TogglePhase::Seeking);
    cascade.updateDriverInputs({true, true, false});
    tick();
    assertMotorCommand(12000); // L1 preempts the selector.
    feed(8);
    assert(testToggle.status().phase == TogglePhase::Seeking);
    fixture::opticalInstalled = false;
    feed();
    assertStopped(); // Disconnection cuts output independently of the next poll.
    assert(!std::isfinite(testToggle.status().hueDeg) && testToggle.status().proximity == -1);
    fixture::opticalInstalled = true;
    feed(10);
    assert(testToggle.status().phase == TogglePhase::Seeking);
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

void autonomousToggle(std::string_view scenario) {
    const bool alreadyMatched = scenario == "auton_toggle_already_matched";
    const bool wantsRed = scenario == "auton_toggle_red";
    fixture::opticalInstalled = true;
    fixture::opticalHue = alreadyMatched ? 220. : 55.;
    AUTON_ALLIANCE_RED.store(wantsRed);
    boot();

    using enum robot::subsystems::ActiveToggle::Result;
    if (scenario == "auton_toggle_invalid") {
        assert(testToggle.alignToAlliance(0) == InvalidTimeout);
        assert(testToggle.alignToAlliance(10001) == InvalidTimeout);
        fixture::autonomous = false;
        assert(testToggle.alignToAlliance() == Cancelled);
        fixture::autonomous = true;
        fixture::driver = true;
        assert(testToggle.alignToAlliance() == Cancelled);
        assertStopped();
        return;
    }
    if (scenario == "auton_toggle_lift_busy") {
        assert(cascade.moveToHeight(25));
        assert(testToggle.alignToAlliance() == Busy); // Even pending lift requests reserve P20.
        tick();
        assertCommand(12000); // 5 in * 2500 mV/in, capped at 12 V.
        assert(testToggle.alignToAlliance() == Busy);
        assertCommand(12000);
        return;
    }
    if (scenario == "auton_toggle_lift_takeover") {
        bool liftStarted = false;
        fixture::delayHook = [&] {
            if (motor(halfMotorIndex).voltage != 0) {
                assertHalfMotorDown();
                assert(cascade.moveToHeight(25));
                liftStarted = true;
            }
            pump();
        };
        assert(testToggle.alignToAlliance(300) == Cancelled);
        assert(liftStarted);
        assertCommand(12000); // P20 now follows the lift, not the old optical request.
        fixture::delayHook = {};
        cascade.stop();
        tick();
        assertStopped();
        return;
    }
    if (scenario == "auton_toggle_stalled") {
        const auto started = pros::millis();
        assert(testToggle.alignToAlliance(100) == SamplerFault);
        assert(pros::millis() - started == 200);
        tick(30); // A delayed sampler may not run an expired request.
        assertStopped();
        return;
    }
    if (scenario == "auton_toggle_timeout") fixture::opticalProximity = 150;
    const auto started = pros::millis();
    bool powered = false, confirmationSeen = false;
    fixture::delayHook = [&] {
        const auto elapsed = pros::millis() - started;
        // Change the live flag mid-run; the requested target must stay latched.
        if (elapsed == 10) AUTON_ALLIANCE_RED.store(!wantsRed);
        if (elapsed == 90) {
            if (scenario == "auton_toggle_disconnect") fixture::opticalInstalled = false;
            else if (scenario == "auton_toggle_bad_feedback") fixture::opticalHue = PROS_ERR_F;
            else if (scenario == "auton_toggle_motor_fault") fixture::missingMotorPort = motorPorts[halfMotorIndex];
            else if (scenario == "auton_toggle_disabled") fixture::autonomous = false;
            else if (scenario == "auton_toggle_cancel") cascade.stop();
            else if (scenario != "auton_toggle_timeout") fixture::opticalHue = wantsRed ? 359. : 220.;
        }
        pump();
        assert(motor(0).voltage == 0 && motor(1).voltage == 0);
        if (motor(halfMotorIndex).voltage != 0) {
            powered = true;
            assertHalfMotorDown();
        }
        if (elapsed >= 10 && fixture::opticalHue == (wantsRed ? 359. : 220.)) {
            const auto observed = testToggle.status().observed;
            if (observed == (wantsRed ? toggle_color::Color::Red : toggle_color::Color::Blue)) {
                assertStopped();
                if (!confirmationSeen) {
                    assert(testToggle.status().phase != toggle_color::Phase::Matched); // One fresh read is not enough.
                    confirmationSeen = true;
                }
            }
        }
    };
    const auto result = testToggle.alignToAlliance(300);
    fixture::delayHook = {};
    if (scenario == "auton_toggle_timeout") {
        assert(result == TimedOut && !powered);
        assert(pros::millis() - started == 300);
    } else if (scenario == "auton_toggle_disconnect" || scenario == "auton_toggle_bad_feedback") {
        assert(result == SensorFault && powered);
    } else if (scenario == "auton_toggle_motor_fault") {
        assert(result == MotorFault && powered);
    } else if (scenario == "auton_toggle_disabled" || scenario == "auton_toggle_cancel") {
        assert(result == Cancelled && powered);
    } else {
        assert(result == Matched && confirmationSeen && powered != alreadyMatched);
        assert(testToggle.status().phase == toggle_color::Phase::Matched);
    }
    assertStopped();
    fixture::autonomous = true;
    fixture::opticalInstalled = true;
    fixture::opticalHue = 55.;
    fixture::opticalProximity = 151;
    fixture::missingMotorPort = 0;
    for (int i = 0; i < 10; ++i) tick(); // No automatic re-arm in auton after any exit.
    assertStopped();
    if (wantsRed) {
        AUTON_ALLIANCE_RED.store(false);
        fixture::opticalHue = 220.;
        const auto restarted = pros::millis();
        fixture::delayHook = [] { pump(); assertStopped(); };
        assert(testToggle.alignToAlliance(200) == Matched);
        // The prior match cannot satisfy a second invocation.
        assert(pros::millis() - restarted >= robot::subsystems::active_toggle_config::sampleMs);
        fixture::delayHook = {};
    }
}
}

int main(int argc, char** argv) {
    assert(argc == 2);
    const std::string_view scenario = argv[1];
    if (scenario == "pid_raise") pidRaise();
    else if (scenario == "raise_options") raiseOptions();
    else if (scenario == "reject_lower_target") rejectLowerTarget();
    else if (scenario.starts_with("auton_bottom_")) autonomousBottom(scenario);
    else if (scenario.starts_with("scoring_release_")) scoringRelease(scenario);
    else if (scenario == "driver_b_home") driverHomeButton();
    else if (scenario == "driver_intake_lift") driverIntakeLift();
    else if (scenario == "auton_intake_lift") autonomousIntakeLift();
    else if (scenario == "driver_b_home_rotation_fault") driverHomeFault(true);
    else if (scenario == "driver_b_home_motor_fault") driverHomeFault(false);
    else if (scenario.starts_with("driver_switch_")) driverSwitch(scenario);
    else if (scenario.starts_with("driver_seat_")) driverSeatAbort(scenario);
    else if (scenario == "driver_motor_group") driverMotorGroup();
    else if (scenario == "driver_bottom_manual") driverBottomManual();
    else if (scenario == "driver_color_toggle") driverColorToggle();
    else if (scenario.starts_with("auton_toggle_")) autonomousToggle(scenario);
    else if (scenario == "color_classification") colorClassification();
    else assert(false && "Unknown scenario");
    std::printf("Cascade sampler + estimator: %s: PASS\n", argv[1]);
}
