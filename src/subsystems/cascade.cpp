#include "subsystems/cascade.hpp"
#include "subsystems/cascade_config.hpp"
#include "subsystems/active_toggle.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <optional>

#include "pros/adi.hpp"
#include "pros/device.hpp"
#include "pros/error.h"
#include "pros/misc.hpp"
#include "pros/motors.hpp"
#include "pros/rotation.hpp"
#include "pros/rtos.hpp"
#include "robot/mode.hpp"
#include "robot/cascade_capture.hpp"
#include "robot/competition.hpp"

namespace cascade_bringup {
namespace {
// All ports stay positive. Output commands apply the individual reversal signs.
pros::Motor motors[3] {{motorPorts[0], pros::MotorGears::blue},
                       {motorPorts[1], pros::MotorGears::blue},
                       {motorPorts[2], pros::MotorGears::green}};
pros::Rotation rotation(rotationPort);
pros::adi::DigitalIn bottomSwitch(bottomSwitchPort);
robot::subsystems::ActiveToggle* activeToggle = nullptr;
pros::Mutex mutex;
pros::Mutex heightRequestMutex; // Protect only request copies/phase publication, never lift travel.
cascade_manual::Controller control(initialReversals);
cascade_home::SwitchReturnController returnHome(switchReturnConfig);
cascade_home::PidController driverHeight(autonomousRaiseConfig);
struct DriverHeightRequest { unsigned epoch; float targetIn; };
std::optional<DriverHeightRequest> pendingDriverHeight; // guarded by heightRequestMutex
// A fixed carry target needs only a generation token, not the height mutex.
std::atomic<unsigned> pendingAutonomousIntake{0};
constexpr auto intakeHeightConfig = [] {
    auto config = autonomousRaiseConfig;
    config.targetHeightIn = intakeCarryHeightIn;
    config.timeoutMs = intakeCarryTimeoutMs;
    return config;
}();
cascade_home::PidController autonomousIntakeHeight(intakeHeightConfig);
cascade_home::PidController autonomousHeight(autonomousRaiseConfig);
cascade_home::SwitchReturnController autonomousReturn(switchReturnConfig);
// Estimated ceiling inside the characterized mid-travel band, not a physical end stop.
cascade_breakaway::Controller breakaway(bottomHeightIn, 37.5, breakawayTransferConfig);
enum class HeightKind { RaisePid, ReturnToBottom, Breakaway, LowerPid };
std::atomic<HeightKind> requestedKind{HeightKind::RaisePid};
HeightKind activeKind = HeightKind::RaisePid; // sampler-owned
// One autonomous-callback producer, one persistent sampler consumer. Callbacks
// publish values, never hold a mutex while waiting for lift travel.
std::atomic<unsigned> heightEpoch{1}, requestedHeightEpoch{0};
std::atomic<bool> heightPending{false};
std::atomic<bool> heightStartRejected{false};
std::atomic<float> requestedHeight{10};
std::atomic<uint32_t> requestedTimeout{10000};
std::atomic<int> requestedMinVoltageMv{0}, requestedMaxVoltageMv{12000};
std::atomic<uint32_t> requestedStarted{0};
std::atomic<bool> heightFeedbackHealthy{false};
std::atomic<uint32_t> heightFeedbackAt{0};
std::atomic<cascade_home::Phase> heightPhase{cascade_home::Phase::Idle};
unsigned activeHeightEpoch = 0; // sampler-owned
unsigned observedEpoch = 0; // cancel old controllers even if fresh inputs arrive before this tick
bool manualHalfOnly = false; // Sampler-owned, latched only for the current L2 hold.
std::atomic<bool> manualEnabled{false}, manualUp{false}, manualDown{false}, homeRequested{false}, homeActive{false};
std::atomic<uint32_t> manualUpdated{0};
std::atomic<unsigned> manualEpoch{0};
std::atomic<unsigned> driverHomeContactEpoch{0}; // Sampler publishes; claw output task consumes.
cascade_estimation::Estimator estimator(encoderConfig);
Diagnostics diagnostics;
bool startupPositionZeroed = false; // one successful device reset per program run
std::array<uint32_t, 3> commandWriteUs{};
std::array<bool, 3> commandWriteOk{};
uint32_t lastCaptureDiagnosticsMs = 0;
bool haveCaptureDiagnostics = false;
cascade_capture::Sample captureDiagnostics;

bool autonomousEnabled() { return robot::autonomousEnabled(); } // field or SELECT-tab test run
bool heightEnabled(HeightKind kind) {
    return kind == HeightKind::Breakaway ? robot::fieldAutonomousEnabled() : autonomousEnabled();
}
cascade_home::State breakawayHeightState() {
    const auto state = breakaway.state();
    using cascade_breakaway::Phase;
    if (state.active()) return {cascade_home::Phase::Running, state.commandMv};
    switch (state.phase) {
        case Phase::Complete: return {cascade_home::Phase::Completed, 0};
        case Phase::SensorFault: return {cascade_home::Phase::SensorFault, 0};
        case Phase::TimedOut: return {cascade_home::Phase::TimedOut, 0};
        default: return {cascade_home::Phase::Cancelled, 0};
    }
}

cascade_home::State autonomousLiftState() {
    if (activeKind == HeightKind::Breakaway) return breakawayHeightState();
    return activeKind == HeightKind::ReturnToBottom ? autonomousReturn.state() : autonomousHeight.state();
}

void apply(const cascade_manual::State& state) {
    // Both automatic paths retain the same HOLD mode as manual driver control.
    for (unsigned i = 0; i < 3; ++i) {
        const auto result = state.commandMv[i] ? motors[i].move_voltage(state.commandMv[i]) : motors[i].brake();
        commandWriteUs[i] = pros::micros();
        commandWriteOk[i] = result == 1;
    }
}

void sample() {
    const uint32_t sampleStartUs = pros::micros();
    cascade_capture::Sample capture;
    cascade_estimation::Inputs input;
    capture.rotationReadStartUs = pros::micros();
    input.externalConnected = rotation.is_installed();
    if (input.externalConnected) {
        if (!startupPositionZeroed) {
            startupPositionZeroed = rotation.reset_position() == 1;
            // Read on the next sampling tick, not from a pre-reset cached frame.
            // Until reset succeeds the bottom reference remains pending.
        } else {
            const auto position = rotation.get_position(); // continuous centidegrees, not wrapped angle
            capture.rotationRead = true; // A software poll, not proof of a fresh sensor packet.
            input.externalValid = position != PROS_ERR;
            if (input.externalValid) input.externalDegrees = position / 100.0;
        }
    }
    capture.rotationReadEndUs = pros::micros();
    capture.rotationReadMs = pros::millis();
    std::array<bool, 3> connected;
    for (unsigned i = 0; i < 3; ++i)
        connected[i] = pros::Device::get_plugged_type(motorPorts[i]) == pros::DeviceType::motor;
    activeToggle->pollOptical(pros::millis());
    input.timestampMs = pros::millis();
    mutex.take(TIMEOUT_MAX);
    estimator.update(input);
    diagnostics.encoder = estimator.state();
    heightFeedbackHealthy.store(diagnostics.encoder.referenceValid && diagnostics.encoder.heightValid &&
                                diagnostics.encoder.externalConnected && std::isfinite(diagnostics.encoder.heightIn));
    heightFeedbackAt.store(input.timestampMs);
    diagnostics.rawInputDegrees = input.externalDegrees;
    diagnostics.rawInputValid = input.externalValid;
    diagnostics.motorConnected = connected;
    diagnostics.bottomContact = cascade_home::readBottomContact(bottomSwitch.get_value(), bottomSwitchPressedHigh);
    diagnostics.relativeOutputDegrees = diagnostics.encoder.referenceValid ?
        diagnostics.encoder.externalDegrees / inputRevolutionsPerOutput : cascade_estimation::unavailable;
    const unsigned epoch = heightEpoch.load();
    if (observedEpoch != epoch) {
        observedEpoch = epoch;
        manualHalfOnly = false;
        autonomousHeight.cancel(); autonomousReturn.cancel(); returnHome.cancel(); control.stop();
        driverHeight.cancel();
        autonomousIntakeHeight.cancel();
        breakaway.cancel();
        diagnostics.autonomousHeight = autonomousLiftState();
        diagnostics.returnHome = returnHome.state();
    }
    bool request = false;
    std::optional<DriverHeightRequest> driverHeightRequest;
    const auto autonomousIntakeRequest = pendingAutonomousIntake.exchange(0);
    const bool wasActive = autonomousHeight.state().active() || autonomousReturn.state().active() ||
                           breakaway.state().active();
    // A new target may arrive while the old controller runs. Copy the complete
    // target/timeout/voltage snapshot together; never wait in the sampler.
    if (heightRequestMutex.take(0)) {
        driverHeightRequest = pendingDriverHeight;
        pendingDriverHeight.reset();
        request = heightPending.exchange(false);
        if (request) {
            activeHeightEpoch = requestedHeightEpoch.load();
            observedEpoch = activeHeightEpoch; // May have arrived after this tick's initial epoch read.
            activeKind = requestedKind.load();
            breakaway.cancel(); // A new request takes sole lift ownership on this tick.
            auto config = autonomousRaiseConfig;
            // lowerToHeight(): same controller and request path, downward-only gains.
            if (activeKind == HeightKind::LowerPid) config = autonomousLowerConfig;
            config.targetHeightIn = std::max(bottomHeightIn, double(requestedHeight.load()));
            config.timeoutMs = requestedTimeout.load();
            config.maxVoltageMv = requestedMaxVoltageMv.load();
            config.minVoltageMv = requestedMinVoltageMv.load();
            autonomousHeight = cascade_home::PidController(config);

            auto bottomConfig = switchReturnConfig;
            bottomConfig.timeoutMs = requestedTimeout.load();
            autonomousReturn = cascade_home::SwitchReturnController(bottomConfig);
            diagnostics.autonomousReturningToBottom = activeKind == HeightKind::ReturnToBottom;
            diagnostics.autonomousTargetIn = diagnostics.autonomousReturningToBottom ? bottomHeightIn : config.targetHeightIn;
            returnHome.cancel();
            diagnostics.returnHome = returnHome.state();
        }
        heightRequestMutex.give();
    }
    bool toggleAllowed = false;
    unsigned contactedHomeEpoch = 0;
    if (request || wasActive) {
        driverHeight.cancel();
        manualHalfOnly = false;
        const bool enabled = heightEnabled(activeKind) && activeHeightEpoch == heightEpoch.load();
        if (activeKind == HeightKind::Breakaway) {
            const bool allConnected = connected[0] && connected[1] && connected[2];
            const bool previousWriteOk = request || (commandWriteOk[0] && commandWriteOk[1] && commandWriteOk[2]);
            breakaway.update(input.timestampMs, enabled, request, allConnected && previousWriteOk, diagnostics.encoder);
        } else {
            auto feedback = diagnostics.encoder;
            for (const bool online : connected) feedback.heightValid &= online;
            if (activeKind == HeightKind::ReturnToBottom)
                autonomousReturn.update(input.timestampMs, enabled, false, request, feedback, diagnostics.bottomContact);
            else
                autonomousHeight.update(input.timestampMs, enabled, false, request, feedback);
        }
        control.stop();
        diagnostics.autonomousHeight = autonomousLiftState();
        if (diagnostics.autonomousHeight.active()) control.setVoltage(diagnostics.autonomousHeight.commandMv);
        diagnostics.control = control.state();
        // A mode/generation change between sampling and output must command zero.
        if (!heightEnabled(activeKind) || activeHeightEpoch != heightEpoch.load()) {
            autonomousHeight.cancel(); autonomousReturn.cancel(); control.stop();
            breakaway.cancel();
            diagnostics.autonomousHeight = autonomousLiftState();
            diagnostics.control = control.state();
        }
    } else {
        const unsigned token = manualEpoch.load();
        // Driver may publish after this tick's encoder timestamp. Compare the
        // snapshot with a later clock read so a fresh B edge isn't discarded.
        const uint32_t lastDriverInputMs = manualUpdated.load();
        cascade_manual::DriverInputs gated{manualEnabled.load() && token == heightEpoch.load() &&
            robot::driverEnabled() &&
            uint32_t(pros::millis() - lastDriverInputMs) <= 50, manualUp.load(), manualDown.load()};
        auto homeFeedback = diagnostics.encoder;
        // Do not start or continue the automatic move with a missing lift motor.
        for (const bool online : connected) homeFeedback.heightValid &= online;
        const bool homeRequest = homeRequested.exchange(false);
        const bool homeWasActive = returnHome.state().active();
        const bool driverHeightWasActive = driverHeight.state().active();
        returnHome.update(input.timestampMs, gated.enabled, gated.positive || gated.negative,
                          homeRequest, homeFeedback, diagnostics.bottomContact);
        const bool heightAllowed = !DRIVER_SETUP_ALIGNMENT && gated.enabled && !gated.positive && !gated.negative &&
                                   !homeRequest && !homeWasActive && !returnHome.state().active();
        const bool startDriverHeight = heightAllowed && !driverHeightWasActive &&
                                       driverHeightRequest && driverHeightRequest->epoch == token;
        if (startDriverHeight) {
            auto config = intakeHeightConfig;
            config.targetHeightIn = std::max(bottomHeightIn, double(driverHeightRequest->targetIn));
            driverHeight = cascade_home::PidController(config);
        }
        driverHeight.update(input.timestampMs, heightAllowed, false, startDriverHeight, homeFeedback);
        control.update(gated);
        if (returnHome.state().active()) control.setVoltage(returnHome.state().commandMv);
        else if (driverHeight.state().active()) control.setVoltage(driverHeight.state().commandMv);
        if (!gated.enabled || !gated.negative) {
            manualHalfOnly = false;
        } else if (diagnostics.bottomContact == cascade_home::BottomContact::Pressed) {
            manualHalfOnly = true;
        }
        if (token != heightEpoch.load() || !robot::driverEnabled()) {
            manualHalfOnly = false;
            returnHome.cancel(); driverHeight.cancel(); control.stop();
        }
        if (returnHome.reachedBottomThisUpdate()) contactedHomeEpoch = token;
        diagnostics.returnHome = returnHome.state(); diagnostics.control = control.state();
        // Keep P4/P19 stopped for the rest of this L2 hold once H is pressed.
        // This mask never applies to the B macro, L1, or autonomous commands.
        if (manualHalfOnly && !gated.positive)
            for (unsigned i = 0; i < 3; ++i)
                if (i != halfMotorIndex) diagnostics.control.commandMv[i] = 0;
        toggleAllowed = !DRIVER_SETUP_ALIGNMENT && gated.enabled && robot::driverEnabled() &&
                        token == heightEpoch.load() &&
                        !gated.positive && !gated.negative && !homeRequest && !homeWasActive &&
                        !returnHome.state().active() && !startDriverHeight && !driverHeightWasActive &&
                        !driverHeight.state().active() && connected[halfMotorIndex];
    }
    diagnostics.driverHeight = driverHeight.state();
    // P20 is shared. Toggle contributes only when the lift is not driving;
    // the cascade sampler applies reversals and remains the only motor writer.
    auto toggle = activeToggle->update(toggleAllowed, request || wasActive, connected[halfMotorIndex]);
    activeToggle->validateOutput(toggle);
    // The assist is deliberately outside the explicit height-job state:
    // route waits still observe their own job, and an optical job can preempt
    // the assist without losing its cascade generation or shared motor.
    const auto intakeAllowed = [&] {
        return autonomousEnabled() && !robot::driverEnabled() && epoch == heightEpoch.load() &&
               !request && !wasActive && !heightPending.load() &&
               !toggle.autonToken && !activeToggle->autonomousAlignmentActive();
    };
    const bool startIntakeLift = autonomousIntakeRequest != 0 && autonomousIntakeRequest == epoch;
    if (!intakeAllowed()) {
        autonomousIntakeHeight.cancel();
    } else if (startIntakeLift || autonomousIntakeHeight.state().active()) {
        auto feedback = diagnostics.encoder;
        for (const bool online : connected) feedback.heightValid &= online;
        autonomousIntakeHeight.update(input.timestampMs, true, false, startIntakeLift, feedback);
        if (!intakeAllowed()) autonomousIntakeHeight.cancel();
        if (autonomousIntakeHeight.state().active()) {
            control.setVoltage(autonomousIntakeHeight.state().commandMv);
            diagnostics.control = control.state();
        }
    }
    diagnostics.autonomousIntakeHeight = autonomousIntakeHeight.state();
    const bool useToggle = toggle.voltageMv &&
        diagnostics.control.commandMv[0] == 0 && diagnostics.control.commandMv[1] == 0 &&
        diagnostics.control.commandMv[halfMotorIndex] == 0;
    if (useToggle) {
        diagnostics.control.enabled = true;
        diagnostics.control.commandMv[halfMotorIndex] =
            diagnostics.control.reversed[halfMotorIndex] ? -toggle.voltageMv : toggle.voltageMv;
    }
    apply(diagnostics.control);
    if (toggle.autonToken) {
        const bool accepted = commandWriteOk[halfMotorIndex];
        if (!accepted && useToggle) {
            diagnostics.control.commandMv[halfMotorIndex] = 0;
            apply(diagnostics.control); // Attempt to brake after a failed powered write.
        }
        activeToggle->acknowledgeOutput(toggle, accepted);
    }
    const auto& output = diagnostics.control;
    const int liftMv = output.reversed[halfMotorIndex] ? -output.commandMv[halfMotorIndex]
                                                     : output.commandMv[halfMotorIndex];
    // Publish completion only after the sampler wrote the stop command.
    if (heightRequestMutex.take(0)) {
        if (activeHeightEpoch == requestedHeightEpoch.load() && activeHeightEpoch == heightEpoch.load())
            heightPhase.store(diagnostics.autonomousHeight.phase);
        heightRequestMutex.give();
    }
    homeActive.store(returnHome.state().active());
    if (contactedHomeEpoch && contactedHomeEpoch == heightEpoch.load())
        driverHomeContactEpoch.store(contactedHomeEpoch);
    // Only copy data here. Formatting and USB writes are on the capture task.
    capture.timeMs = input.timestampMs;
    capture.mode = robot::autonomousEnabled() ? 2 : robot::driverEnabled() ? 1 : 0;
    capture.driverHome = diagnostics.returnHome.phase;
    capture.bottomContact = diagnostics.bottomContact;
    if (activeKind == HeightKind::Breakaway && capture.mode != 1) capture.breakaway = breakaway.state();
    capture.rawDegrees = input.externalValid ? input.externalDegrees : cascade_capture::unknown;
    capture.rotationValid = input.externalValid;
    capture.referenceValid = diagnostics.encoder.referenceValid;
    capture.relativeDegrees = capture.referenceValid ? diagnostics.encoder.externalDegrees : cascade_capture::unknown;
    capture.height = diagnostics.encoder.heightValid ? diagnostics.encoder.heightIn : cascade_capture::unknown;
    capture.speed = diagnostics.encoder.speedValid ? diagnostics.encoder.speedIps : cascade_capture::unknown;
    capture.commandMv = diagnostics.control.commandMv;
    capture.logicalCommandMv = liftMv;
    capture.commandWriteUs = commandWriteUs;
    capture.commandWriteOk = commandWriteOk;
    capture.connected = connected;
    mutex.give();

    // Diagnostic motor encoders are recorded separately; they never feed height.
    const bool slow = !haveCaptureDiagnostics || uint32_t(input.timestampMs - lastCaptureDiagnosticsMs) >= 100;
    if (slow) {
        lastCaptureDiagnosticsMs = input.timestampMs;
        haveCaptureDiagnostics = true;
        captureDiagnostics = cascade_capture::Sample{};
    }
    for (unsigned i = 0; i < 3; ++i) {
        capture.motorReadStartUs[i] = pros::micros();
        if (connected[i]) {
            capture.motorTicks[i] = motors[i].get_raw_position(&capture.motorStamp[i]);
            capture.motorValid[i] = capture.motorTicks[i] != PROS_ERR;
            const auto position = motors[i].get_position();
            const auto units = motors[i].get_encoder_units();
            if (std::isfinite(position) && position != PROS_ERR_F) {
                if (units == pros::MotorUnits::degrees) capture.motorDegrees[i] = position;
                else if (units == pros::MotorUnits::rotations) capture.motorDegrees[i] = position * 360;
                // Raw counts remain available; do not invent a counts-to-degrees ratio.
            }
            const auto rpm = motors[i].get_actual_velocity();
            if (std::isfinite(rpm) && rpm != PROS_ERR_F) capture.motorRpm[i] = rpm;
            if (slow) {
                const auto mv = motors[i].get_voltage(), current = motors[i].get_current_draw();
                const auto temperature = motors[i].get_temperature();
                if (mv != PROS_ERR) captureDiagnostics.motorMv[i] = mv;
                if (current != PROS_ERR) captureDiagnostics.currentMa[i] = current;
                if (std::isfinite(temperature) && temperature != PROS_ERR_F)
                    captureDiagnostics.temperatureC[i] = temperature;
            }
            capture.motorMv[i] = captureDiagnostics.motorMv[i];
            capture.currentMa[i] = captureDiagnostics.currentMa[i];
            capture.temperatureC[i] = captureDiagnostics.temperatureC[i];
        }
        capture.motorReadEndUs[i] = pros::micros();
    }
    capture.diagMs = lastCaptureDiagnosticsMs;
    capture.samplerUs = uint32_t(pros::micros() - sampleStartUs);
    cascade_capture::append(capture);
}

void sampleTask() {
    std::uint32_t wake = pros::millis();
    while (true) {
        sample();
        pros::Task::delay_until(&wake, 10);
    }
}

} // namespace

void initialize(robot::subsystems::ActiveToggle& toggle) {
    static bool initialized = false;
    if (initialized) return;
    initialized = true;
    activeToggle = &toggle;
    toggle.initialize({
        [] { return heightEpoch.load(); },
        [] {
            return requestedHeightEpoch.load() == heightEpoch.load() &&
                   (heightPending.load() || heightPhase.load() == cascade_home::Phase::Running);
        },
    });
    for (auto& motor : motors) motor.set_brake_mode(pros::MotorBrake::hold);
    stop();
    estimator.initializeAtBottom(); // start fully down; sampler resets P6 once before referencing
    cascade_capture::initialize(); // Passive recording only: no new input or motion path.
    sample();
    static pros::Task sampler(sampleTask, "lift-sample");
}

void updateDriverInputs(const cascade_manual::DriverInputs& inputs, bool returnHomeRequest) {
    const unsigned token = heightEpoch.load();
    const bool enabled = inputs.enabled && robot::driverEnabled();
    manualEnabled.store(enabled); manualUp.store(inputs.positive); manualDown.store(inputs.negative);
    manualEpoch.store(token); manualUpdated.store(pros::millis());
    if (returnHomeRequest && enabled) homeRequested.store(true);
}

bool moveToHeightInDriver(double floorHeightIn) {
    const auto target = static_cast<float>(floorHeightIn);
    const auto epoch = heightEpoch.load();
    const auto allowed = [&] {
        return !DRIVER_SETUP_ALIGNMENT && robot::driverEnabled() && heightEpoch.load() == epoch &&
               manualEpoch.load() == epoch && manualEnabled.load() &&
               uint32_t(pros::millis() - manualUpdated.load()) <= 50 &&
               !manualUp.load() && !manualDown.load() && !homeRequested.load() && !homeActive.load();
    };
    if (!std::isfinite(target) || !allowed() || !heightRequestMutex.take(10)) return false;
    const bool accepted = allowed(); // Mode or generation can change while publishing.
    if (accepted) pendingDriverHeight = DriverHeightRequest{epoch, target};
    heightRequestMutex.give();
    return accepted;
}

unsigned captureLiftGeneration() { return heightEpoch.load(); }

bool canMoveToCarryHeightInAutonomous(unsigned captureGeneration) {
    return captureGeneration != 0 && autonomousEnabled() && !robot::driverEnabled() &&
           heightEpoch.load() == captureGeneration && activeToggle && !activeToggle->autonomousAlignmentActive() &&
           !heightPending.load() && !(requestedHeightEpoch.load() == captureGeneration &&
                                      heightPhase.load() == cascade_home::Phase::Running);
}

bool moveToCarryHeightInAutonomous(unsigned captureGeneration) {
    if (!canMoveToCarryHeightInAutonomous(captureGeneration)) return false;
    pendingAutonomousIntake.store(captureGeneration);
    return canMoveToCarryHeightInAutonomous(captureGeneration); // The sampler also checks before output.
}

bool returnHomeActive() { return homeActive.load(); }

bool consumeDriverHomeContact() {
    const auto token = driverHomeContactEpoch.exchange(0);
    return token != 0 && robot::driverEnabled() && token == heightEpoch.load() && token == manualEpoch.load() &&
           manualEnabled.load() && !manualUp.load() && !manualDown.load() &&
           uint32_t(pros::millis() - manualUpdated.load()) <= 50;
}

namespace {
bool startHeightRequest(double floorHeightIn, uint32_t timeoutMs, int minVoltageMv, int maxVoltageMv,
                        HeightKind kind = HeightKind::RaisePid) {
    const auto timeoutLimit = kind == HeightKind::Breakaway ? cascade_breakaway::timeoutMs : 10000;
    if (!heightEnabled(kind) || !std::isfinite(floorHeightIn) || !std::isfinite(static_cast<float>(floorHeightIn)) ||
        timeoutMs == 0 || timeoutMs > timeoutLimit ||
        minVoltageMv < 0 || minVoltageMv > maxVoltageMv || maxVoltageMv > 12000) {
        heightStartRejected.store(true);
        return false;
    }
    // Latest valid command wins, including a request not yet consumed. A short
    // bounded publication lock prevents mixed targets/limits; no motor I/O here.
    unsigned previous = heightEpoch.load();
    if (!heightRequestMutex.take(10)) {
        heightStartRejected.store(true);
        return false;
    }
    if (!heightEnabled(kind) || !heightEpoch.compare_exchange_strong(previous, previous + 1)) {
        heightRequestMutex.give();
        heightStartRejected.store(true);
        return false; // Stop/disable during handoff wins over this request.
    }
    heightStartRejected.store(false);
    const unsigned token = previous + 1;
    requestedHeight.store(static_cast<float>(floorHeightIn)); requestedTimeout.store(timeoutMs);
    requestedMinVoltageMv.store(minVoltageMv); requestedMaxVoltageMv.store(maxVoltageMv);
    requestedStarted.store(pros::millis());
    requestedHeightEpoch.store(token);
    requestedKind.store(kind);
    heightPhase.store(cascade_home::Phase::Running);
    heightPending.store(true);
    heightRequestMutex.give();
    return heightEnabled(kind) && heightEpoch.load() == token;
}
} // namespace

bool runBreakawayTest() {
    if (!startHeightRequest(bottomHeightIn + cascade_breakaway::riseIn, cascade_breakaway::timeoutMs,
                            0, cascade_breakaway::ceilingMv, HeightKind::Breakaway)) return false;
    const auto token = requestedHeightEpoch.load();
    const auto start = requestedStarted.load();
    // Let the sampler log a sensor fault itself. The match height wait
    // preemptively invalidates unhealthy feedback and can erase that reason.
    while (heightEnabled(HeightKind::Breakaway) && heightEpoch.load() == token &&
           uint32_t(pros::millis() - start) <= cascade_breakaway::timeoutMs + 100) {
        const auto phase = heightPhase.load();
        if (!heightPending.load() && phase != cascade_home::Phase::Running)
            return phase == cascade_home::Phase::Completed;
        pros::delay(10);
    }
    auto expected = token;
    heightEpoch.compare_exchange_strong(expected, token + 1);
    return false;
}

bool moveToHeight(double floorHeightIn, uint32_t timeoutMs, HeightMoveOptions options) {
    if (!std::isfinite(options.minVoltage) || !std::isfinite(options.maxVoltage) ||
        options.minVoltage < 0 || options.minVoltage > options.maxVoltage || options.maxVoltage > 12) {
        heightStartRejected.store(true);
        return false;
    }
    // Validate volts before converting; publish one owned millivolt snapshot.
    return startHeightRequest(floorHeightIn, timeoutMs,
                             int(std::lround(options.minVoltage * 1000)),
                             int(std::lround(options.maxVoltage * 1000)));
}

bool returnToBottom(uint32_t timeoutMs) {
    return startHeightRequest(bottomHeightIn, timeoutMs, 0, 12000, HeightKind::ReturnToBottom);
}

bool lowerToHeight(double floorHeightIn, uint32_t timeoutMs, HeightMoveOptions options) {
    if (!std::isfinite(options.minVoltage) || !std::isfinite(options.maxVoltage) ||
        options.minVoltage < 0 || options.minVoltage > options.maxVoltage || options.maxVoltage > 12) {
        heightStartRejected.store(true);
        return false;
    }
    return startHeightRequest(floorHeightIn, timeoutMs,
                             int(std::lround(options.minVoltage * 1000)),
                             int(std::lround(options.maxVoltage * 1000)), HeightKind::LowerPid);
}

bool heightMotionHealthy() {
    const auto phase = heightPhase.load();
    return autonomousEnabled() && requestedHeightEpoch.load() == heightEpoch.load() &&
           heightFeedbackHealthy.load() && uint32_t(pros::millis() - heightFeedbackAt.load()) <= autonomousRaiseConfig.maxFeedbackAgeMs &&
           (heightPending.load() || phase == cascade_home::Phase::Running || phase == cascade_home::Phase::Completed) &&
           // Do not let a stalled sampler's pending/running job appear healthy indefinitely.
           (phase == cascade_home::Phase::Completed ||
            uint32_t(pros::millis() - requestedStarted.load()) <= requestedTimeout.load() + 100);
}

bool waitForHeight() {
    const unsigned token = requestedHeightEpoch.load();
    while (heightEpoch.load() == token && heightMotionHealthy() &&
           (heightPending.load() || heightPhase.load() == cascade_home::Phase::Running)) pros::delay(10);
    const bool completed = heightMotionHealthy() && heightEpoch.load() == token &&
                           heightPhase.load() == cascade_home::Phase::Completed;
    if (!completed) {
        auto expected = token;
        heightEpoch.compare_exchange_strong(expected, token + 1);
    }
    return completed;
}

void stop() {
    heightEpoch.fetch_add(1);
    heightPending.store(false);
    manualEnabled.store(false); homeRequested.store(false); homeActive.store(false);
    driverHomeContactEpoch.store(0);
    heightPhase.store(cascade_home::Phase::Cancelled);
    // The persistent sampler is the sole lift-output owner and consumes this
    // invalidation within its next 10ms tick, even if the callback is deleted.
}

Diagnostics status() {
    mutex.take(TIMEOUT_MAX);
    auto value = diagnostics;
    value.autonomousStartRejected = heightStartRejected.load();
    mutex.give();
    return value;
}

const char* referenceName(cascade_estimation::ReferenceStatus reference) {
    switch (reference) {
        case cascade_estimation::ReferenceStatus::Pending: return "PENDING";
        case cascade_estimation::ReferenceStatus::Ready: return "READY";
        case cascade_estimation::ReferenceStatus::Lost: return "LOST: RESTART DOWN";
    }
    return "UNKNOWN";
}
} // namespace cascade_bringup
