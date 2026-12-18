#include "subsystems/cascade.hpp"
#include "subsystems/cascade_config.hpp"
#include "subsystems/claw.hpp"
#include <atomic>
#include <cmath>
#include <optional>

#include "pros/adi.hpp"
#include "pros/device.hpp"
#include "pros/error.h"
#include "pros/misc.hpp"
#include "pros/motors.hpp"
#include "pros/optical.hpp"
#include "pros/rotation.hpp"
#include "pros/rtos.hpp"
#include "robot/mode.hpp"
#include "robot/cascade_capture.hpp"
#include "robot/competition.hpp"

extern robot::subsystems::Claw manualClaw; // Existing sole owner of valve H.

namespace cascade_bringup {
namespace {
// All ports stay positive. Output commands apply the individual reversal signs.
pros::Motor motors[3] {{motorPorts[0], pros::MotorGears::blue},
                       {motorPorts[1], pros::MotorGears::blue},
                       {motorPorts[2], pros::MotorGears::green}};
pros::Rotation rotation(rotationPort);
pros::adi::DigitalIn bottomSwitch(bottomSwitchPort);
std::optional<pros::Optical> toggleOptical;
toggle_color::Controller colorToggle(toggleColorConfig);
pros::Mutex mutex;
pros::Mutex heightRequestMutex; // Protect only request copies/phase publication, never lift travel.
cascade_manual::Controller control(initialReversals);
cascade_home::SwitchReturnController returnHome(switchReturnConfig);
cascade_home::Controller autonomousHeight(autonomousHeightConfig);
cascade_home::PidController autonomousLower(scoringLowerConfig);
// Estimated ceiling inside the characterized mid-travel band, not a physical end stop.
cascade_breakaway::Controller breakaway(bottomHeightIn, 37.5, breakawayTransferConfig);
enum class HeightKind { FixedVoltage, LowerToBottom, Breakaway };
std::atomic<HeightKind> requestedKind{HeightKind::FixedVoltage};
HeightKind activeKind = HeightKind::FixedVoltage; // sampler-owned
std::atomic<float> requestedReleaseHeight{0};
std::atomic<uint32_t> requestedReleaseTicket{0};
detail::ReleaseRecord releaseStatus;
uint32_t activeReleaseTicket = 0;
double activeReleaseHeight = 0;
// One autonomous-callback producer, one persistent sampler consumer. Callbacks
// publish values, never hold a mutex while waiting for lift travel.
std::atomic<unsigned> heightEpoch{1}, requestedHeightEpoch{0};
std::atomic<bool> heightPending{false};
std::atomic<bool> heightStartRejected{false};
std::atomic<float> requestedHeight{10};
std::atomic<uint32_t> requestedTimeout{10000};
std::atomic<int> requestedRaiseMv{0}; // 0 = autonomousHeightConfig raise speed
std::atomic<int> requestedMinVoltageMv{0}, requestedMaxVoltageMv{12000};
std::atomic<uint32_t> requestedStarted{0};
std::atomic<bool> heightFeedbackHealthy{false};
std::atomic<uint32_t> heightFeedbackAt{0};
std::atomic<cascade_home::Phase> heightPhase{cascade_home::Phase::Idle};
unsigned activeHeightEpoch = 0; // sampler-owned
unsigned observedEpoch = 0; // cancel old controllers even if fresh inputs arrive before this tick
bool manualHalfOnly = false; // Sampler-owned, latched only for the current L2 hold.
struct ToggleReading {
    toggle_color::Color color = toggle_color::Color::Unknown;
    double hue = cascade_estimation::unavailable;
    bool healthy = false, fresh = false, nearby = false;
    double saturation = cascade_estimation::unavailable;
    int proximity = -1;
};

ToggleReading readToggleOptical(uint32_t now) {
    static ToggleReading latest;
    static uint32_t sampledAt = 0;
    static bool configured = false;
    latest.fresh = false;
    if (!toggleOptical || !toggleOptical->is_installed()) {
        configured = false;
        latest = {};
    } else if (!sampledAt || uint32_t(now - sampledAt) >= toggleOpticalSampleMs) {
        sampledAt = now;
        if (!configured)
            configured = toggleOptical->disable_gesture() == 1 &&
                         toggleOptical->set_integration_time(20) == 1 &&
                         toggleOptical->set_led_pwm(35) == 1;
        if (configured) {
            const double hue = toggleOptical->get_hue(), saturation = toggleOptical->get_saturation();
            const int proximity = toggleOptical->get_proximity();
            const bool healthy = toggle_color::validReading(hue, saturation, proximity);
            latest = {toggle_color::classify(hue, saturation, proximity, toggleColorConfig),
                      healthy ? hue : cascade_estimation::unavailable, healthy, true,
                      healthy && proximity >= toggleColorConfig.minimumSeekProximity,
                      healthy ? saturation : cascade_estimation::unavailable, healthy ? proximity : -1};
        }
    }
    return latest;
}
std::atomic<bool> manualEnabled{false}, manualUp{false}, manualDown{false}, homeRequested{false}, homeActive{false};
std::atomic<uint32_t> manualUpdated{0};
std::atomic<unsigned> manualEpoch{0};
cascade_estimation::Estimator estimator(encoderConfig);
Diagnostics diagnostics;
bool startupPositionZeroed = false; // one successful device reset per program run
std::array<uint32_t, 3> commandWriteUs{};
std::array<bool, 3> commandWriteOk{};
uint32_t lastCaptureDiagnosticsMs = 0;
bool haveCaptureDiagnostics = false;
cascade_capture::Sample captureDiagnostics;
bool returnCoastActive = false; // Sampler-owned legacy scoring brake override.
std::array<pros::MotorBrake, 3> previousBrakeModes {
    pros::MotorBrake::hold, pros::MotorBrake::hold, pros::MotorBrake::hold};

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

void apply(const cascade_manual::State& state) {
    // Preserve the scoring-only coast override. All three motors use their
    // original brake modes outside a scoring return.
    const bool returning = autonomousLower.state().active();
    if (returning != returnCoastActive) {
        for (unsigned i = 0; i < 3; ++i) {
            if (returning) {
                const auto previous = motors[i].get_brake_mode();
                // A missing motor cannot supply a previous mode; retain the
                // last known snapshot (startup fallback is HOLD), not INVALID.
                if (previous != pros::MotorBrake::invalid) previousBrakeModes[i] = previous;
            }
            motors[i].set_brake_mode(returning ? pros::MotorBrake::coast : previousBrakeModes[i]);
        }
        returnCoastActive = returning;
    }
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
    const auto toggleReading = readToggleOptical(pros::millis());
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
        colorToggle.update(false, toggle_color::Color::Unknown, false, false,
                           toggle_color::Color::Unknown, false);
        autonomousHeight.cancel(); autonomousLower.cancel(); returnHome.cancel(); control.stop();
        breakaway.cancel();
        manualClaw.cancelAutomaticRelease(activeReleaseTicket);
        releaseStatus.finish(activeHeightEpoch, ReleaseStatus::Cancelled);
        activeReleaseTicket = 0;
        diagnostics.autonomousHeight = autonomousHeight.state();
        diagnostics.returnHome = returnHome.state();
    }
    bool request = false;
    const bool wasActive = autonomousHeight.state().active() || autonomousLower.state().active() ||
                           breakaway.state().active();
    // A new target may arrive while the old controller runs. Copy the complete
    // target/timeout/voltage snapshot together; never wait in the sampler.
    if (heightRequestMutex.take(0)) {
        request = heightPending.exchange(false);
        if (request) {
            activeHeightEpoch = requestedHeightEpoch.load();
            observedEpoch = activeHeightEpoch; // May have arrived after this tick's initial epoch read.
            activeKind = requestedKind.load();
            breakaway.cancel(); // A new request takes sole lift ownership on this tick.
            activeReleaseTicket = requestedReleaseTicket.load();
            activeReleaseHeight = requestedReleaseHeight.load();
            auto config = autonomousHeightConfig; // raise 70% / lower 15%: see cascade_config.hpp
            // Old routes can ask for heights below the new reference. Treat those
            // as bottom moves instead of driving down until an impossible timeout.
            config.targetHeightIn = std::max(bottomHeightIn, double(requestedHeight.load()));
            config.timeoutMs = requestedTimeout.load();
            if (const int raiseMv = requestedRaiseMv.load(); raiseMv > 0) config.raiseMv = raiseMv;
            config.minVoltageMv = requestedMinVoltageMv.load();
            config.maxVoltageMv = requestedMaxVoltageMv.load();
            diagnostics.autonomousTargetIn = config.targetHeightIn;
            autonomousHeight = cascade_home::Controller(config);
            auto lowerConfig = scoringLowerConfig;
            lowerConfig.timeoutMs = requestedTimeout.load();
            // Lowering-only: do not raise when already below the calibrated bottom.
            if (diagnostics.encoder.heightValid && std::isfinite(diagnostics.encoder.heightIn))
                lowerConfig.targetHeightIn = std::min(lowerConfig.targetHeightIn, diagnostics.encoder.heightIn);
            autonomousLower = cascade_home::PidController(lowerConfig);
            diagnostics.autonomousLowerToBottom = activeKind == HeightKind::LowerToBottom;
            diagnostics.releaseHeightIn = diagnostics.autonomousLowerToBottom ? activeReleaseHeight :
                cascade_estimation::unavailable;
            returnHome.cancel();
            diagnostics.returnHome = returnHome.state();
        }
        heightRequestMutex.give();
    }
    bool toggleAllowed = false;
    if (request || wasActive) {
        manualHalfOnly = false;
        const bool enabled = heightEnabled(activeKind) && activeHeightEpoch == heightEpoch.load();
        if (activeKind == HeightKind::Breakaway) {
            const bool allConnected = connected[0] && connected[1] && connected[2];
            const bool previousWriteOk = request || (commandWriteOk[0] && commandWriteOk[1] && commandWriteOk[2]);
            breakaway.update(input.timestampMs, enabled, request, allConnected && previousWriteOk, diagnostics.encoder);
        } else if (activeKind == HeightKind::LowerToBottom)
            autonomousLower.update(input.timestampMs, enabled, false, request, diagnostics.encoder);
        else autonomousHeight.update(input.timestampMs, enabled, false, request, diagnostics.encoder);
        control.stop();
        const auto heightState = [&] {
            if (activeKind == HeightKind::Breakaway) return breakawayHeightState();
            return activeKind == HeightKind::LowerToBottom ? autonomousLower.state() : autonomousHeight.state();
        };
        diagnostics.autonomousHeight = heightState();
        if (diagnostics.autonomousHeight.active()) control.setVoltage(diagnostics.autonomousHeight.commandMv);
        diagnostics.control = control.state();
        // A mode/generation change between sampling and output must command zero.
        if (!heightEnabled(activeKind) || activeHeightEpoch != heightEpoch.load()) {
            autonomousHeight.cancel(); autonomousLower.cancel(); control.stop();
            breakaway.cancel();
            diagnostics.autonomousHeight = heightState();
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
        returnHome.update(input.timestampMs, gated.enabled, gated.positive || gated.negative,
                          homeRequest, homeFeedback, diagnostics.bottomContact);
        control.update(gated);
        if (returnHome.state().active()) control.setVoltage(returnHome.state().commandMv);
        if (!gated.enabled || !gated.negative) {
            manualHalfOnly = false;
        } else if (diagnostics.bottomContact == cascade_home::BottomContact::Pressed) {
            manualHalfOnly = true;
        }
        if (token != heightEpoch.load() || !robot::driverEnabled()) {
            manualHalfOnly = false;
            returnHome.cancel(); control.stop();
        }
        diagnostics.returnHome = returnHome.state(); diagnostics.control = control.state();
        // Keep P4/P19 stopped for the rest of this L2 hold once H is pressed.
        // This mask never applies to the B macro, L1, or autonomous commands.
        if (manualHalfOnly && !gated.positive)
            for (unsigned i = 0; i < 3; ++i)
                if (i != halfMotorIndex) diagnostics.control.commandMv[i] = 0;
        toggleAllowed = !DRIVER_SETUP_ALIGNMENT && gated.enabled && robot::driverEnabled() &&
                        token == heightEpoch.load() &&
                        !gated.positive && !gated.negative && !homeRequest && !homeWasActive &&
                        !returnHome.state().active() && connected[halfMotorIndex];
    }
    const auto selectedColor = AUTON_ALLIANCE_RED.load() ? toggle_color::Color::Red : toggle_color::Color::Blue;
    const int toggleMv = colorToggle.update(toggleOptical.has_value() && toggleAllowed,
        selectedColor, toggleReading.healthy, toggleReading.fresh, toggleReading.color, toggleReading.nearby);
    diagnostics.toggleObserved = toggleReading.color;
    diagnostics.toggleHueDeg = toggleReading.hue;
    diagnostics.toggleSaturation = toggleReading.saturation;
    diagnostics.toggleProximity = toggleReading.proximity;
    diagnostics.togglePhase = colorToggle.phase();
    if (toggleMv && diagnostics.control.commandMv[0] == 0 && diagnostics.control.commandMv[1] == 0 &&
        diagnostics.control.commandMv[halfMotorIndex] == 0) {
        diagnostics.control.enabled = true;
        diagnostics.control.commandMv[halfMotorIndex] =
            diagnostics.control.reversed[halfMotorIndex] ? -toggleMv : toggleMv;
    }
    const auto& output = diagnostics.control;
    const int liftMv = output.reversed[halfMotorIndex] ? -output.commandMv[halfMotorIndex]
                                                     : output.commandMv[halfMotorIndex];
    apply(diagnostics.control);
    // Retry publication on later ticks even if a completed move could not take
    // this lock. No old request may publish an open over a newer height request.
    if (heightRequestMutex.take(0)) {
        if (activeHeightEpoch == requestedHeightEpoch.load() && activeHeightEpoch == heightEpoch.load()) {
            const auto phase = diagnostics.autonomousHeight.phase;
            if (activeKind == HeightKind::LowerToBottom && releaseStatus.load() == ReleaseStatus::Pending) {
                auto next = ReleaseStatus::Pending;
                if (!autonomousEnabled() || phase == cascade_home::Phase::Cancelled)
                    next = ReleaseStatus::Cancelled;
                else if (phase == cascade_home::Phase::SensorFault || !heightFeedbackHealthy.load())
                    next = ReleaseStatus::SensorFault;
                else if (phase == cascade_home::Phase::TimedOut)
                    next = ReleaseStatus::TimedOut;
                else if (!manualClaw.automaticReleaseCurrent(activeReleaseTicket))
                    next = ReleaseStatus::Superseded;
                else if (diagnostics.encoder.heightIn < activeReleaseHeight) {
                    if (manualClaw.openAutomaticRelease(activeReleaseTicket)) next = ReleaseStatus::OpenCommanded;
                    else next = autonomousEnabled() ? ReleaseStatus::Superseded : ReleaseStatus::Cancelled;
                }
                if (next == ReleaseStatus::Pending && !diagnostics.autonomousHeight.active())
                    next = ReleaseStatus::NotReached;
                releaseStatus.finish(activeHeightEpoch, next);
                if (next != ReleaseStatus::Pending && next != ReleaseStatus::OpenCommanded)
                    manualClaw.cancelAutomaticRelease(activeReleaseTicket);
            }
            heightPhase.store(phase); // after zero on completion/fault
        }
        heightRequestMutex.give();
    }
    homeActive.store(returnHome.state().active());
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

void initialize() {
    static bool initialized = false;
    if (initialized) return;
    initialized = true;
    if constexpr (toggleOpticalPort != 0) toggleOptical.emplace(toggleOpticalPort);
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
bool returnHomeActive() { return homeActive.load(); }

namespace {
bool startHeightRequest(double floorHeightIn, uint32_t timeoutMs, int raiseMv,
                        int minVoltageMv, int maxVoltageMv,
                        HeightKind kind = HeightKind::FixedVoltage, float releaseHeight = 0) {
    const auto timeoutLimit = kind == HeightKind::Breakaway ? cascade_breakaway::timeoutMs : 10000;
    if (!heightEnabled(kind) || !std::isfinite(floorHeightIn) || !std::isfinite(static_cast<float>(floorHeightIn)) ||
        timeoutMs == 0 || timeoutMs > timeoutLimit || raiseMv < 0 || raiseMv > 12000 ||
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
    manualClaw.cancelAutomaticRelease(requestedReleaseTicket.exchange(0));
    releaseStatus.finish(previous, ReleaseStatus::Superseded);
    const auto releaseTicket = kind == HeightKind::LowerToBottom ? manualClaw.armAutomaticRelease() : 0;
    if (kind == HeightKind::LowerToBottom && releaseTicket == 0) {
        heightPending.store(false);
        heightPhase.store(cascade_home::Phase::Cancelled);
        releaseStatus.store(token, ReleaseStatus::Cancelled);
        heightStartRejected.store(true);
        heightRequestMutex.give();
        return false;
    }
    requestedHeight.store(static_cast<float>(floorHeightIn)); requestedTimeout.store(timeoutMs);
    requestedRaiseMv.store(raiseMv);
    requestedMinVoltageMv.store(minVoltageMv); requestedMaxVoltageMv.store(maxVoltageMv);
    requestedStarted.store(pros::millis());
    requestedHeightEpoch.store(token);
    requestedKind.store(kind);
    requestedReleaseHeight.store(releaseHeight);
    requestedReleaseTicket.store(releaseTicket);
    releaseStatus.store(token, kind == HeightKind::LowerToBottom ? ReleaseStatus::Pending : ReleaseStatus::None);
    heightPhase.store(cascade_home::Phase::Running);
    heightPending.store(true);
    heightRequestMutex.give();
    if (heightEnabled(kind) && heightEpoch.load() == token) return true;
    manualClaw.cancelAutomaticRelease(releaseTicket);
    releaseStatus.finish(token, ReleaseStatus::Cancelled);
    return false;
}
} // namespace

bool runBreakawayTest() {
    if (!startHeightRequest(bottomHeightIn + cascade_breakaway::riseIn, cascade_breakaway::timeoutMs,
                            0, 0, cascade_breakaway::ceilingMv, HeightKind::Breakaway)) return false;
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

bool startMoveToHeight(double floorHeightIn, uint32_t timeoutMs, int raiseMv) {
    return startHeightRequest(floorHeightIn, timeoutMs, raiseMv, 0, 12000);
}

bool startMoveToHeight(double floorHeightIn, uint32_t timeoutMs, HeightMoveOptions options) {
    if (!std::isfinite(options.minVoltage) || !std::isfinite(options.maxVoltage) ||
        options.minVoltage < 0 || options.minVoltage > options.maxVoltage || options.maxVoltage > 12) {
        heightStartRejected.store(true);
        return false;
    }
    // Validate volts before converting; publish one owned millivolt snapshot.
    return startHeightRequest(floorHeightIn, timeoutMs, 0,
                             int(std::lround(options.minVoltage * 1000)),
                             int(std::lround(options.maxVoltage * 1000)));
}

bool startRaiseFullSpeed(double floorHeightIn, uint32_t timeoutMs) {
    return startMoveToHeight(floorHeightIn, timeoutMs, 12000);
}

bool startLowerToBottom(uint32_t timeoutMs, LowerToBottomOptions options) {
    // Do not let float conversion round a strict '< height' release upward.
    float threshold = static_cast<float>(options.openClawBelowIn);
    if (double(threshold) > options.openClawBelowIn)
        threshold = std::nextafter(threshold, -INFINITY);
    if (!std::isfinite(options.openClawBelowIn) || !std::isfinite(threshold) ||
        threshold <= scoringLowerConfig.targetHeightIn + scoringLowerConfig.toleranceIn) {
        heightStartRejected.store(true);
        return false; // Invalid options leave the existing request intact.
    }
    return startHeightRequest(scoringLowerConfig.targetHeightIn, timeoutMs, 0, 0, 12000,
                              HeightKind::LowerToBottom, threshold);
}

ReleaseStatus clawReleaseStatus() { return releaseStatus.load(); }

bool waitForClawRelease() {
    if (!heightRequestMutex.take(10)) return false;
    const unsigned token = requestedHeightEpoch.load();
    const auto ticket = requestedReleaseTicket.load();
    const auto started = requestedStarted.load(), timeout = requestedTimeout.load();
    heightRequestMutex.give();
    while (autonomousEnabled() && heightEpoch.load() == token && ticket != 0) {
        const auto phase = releaseStatus.load();
        if (phase == ReleaseStatus::OpenCommanded && manualClaw.automaticReleaseApplied(ticket)) return true;
        if (phase == ReleaseStatus::OpenCommanded && !manualClaw.automaticReleaseQueued(ticket)) return false;
        if (phase != ReleaseStatus::Pending && phase != ReleaseStatus::OpenCommanded) return false;
        if (uint32_t(pros::millis() - started) > timeout + 100) {
            auto expected = token;
            if (heightEpoch.compare_exchange_strong(expected, token + 1)) {
                manualClaw.cancelAutomaticRelease(ticket);
                releaseStatus.finish(token, ReleaseStatus::TimedOut);
                heightPhase.store(cascade_home::Phase::TimedOut);
            }
            return false;
        }
        pros::delay(10);
    }
    return false;
}

bool heightMotionHealthy() {
    const auto phase = heightPhase.load();
    return autonomousEnabled() && requestedHeightEpoch.load() == heightEpoch.load() &&
           heightFeedbackHealthy.load() && uint32_t(pros::millis() - heightFeedbackAt.load()) <= scoringLowerConfig.maxFeedbackAgeMs &&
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
        if (heightEpoch.compare_exchange_strong(expected, token + 1)) {
            manualClaw.cancelAutomaticRelease(requestedReleaseTicket.load());
            releaseStatus.finish(token, ReleaseStatus::Cancelled);
        }
    }
    return completed;
}

bool moveToHeight(double floorHeightIn, uint32_t timeoutMs, HeightMoveOptions options) {
    return startMoveToHeight(floorHeightIn, timeoutMs, options) && waitForHeight();
}

void stop() {
    manualClaw.cancelAutomaticRelease();
    const unsigned token = heightEpoch.fetch_add(1);
    heightPending.store(false);
    releaseStatus.finish(token, ReleaseStatus::Cancelled);
    manualEnabled.store(false); homeRequested.store(false); homeActive.store(false);
    heightPhase.store(cascade_home::Phase::Cancelled);
    // The persistent sampler is the sole lift-output owner and consumes this
    // invalidation within its next 10ms tick, even if the callback is deleted.
}

Diagnostics status() {
    mutex.take(TIMEOUT_MAX);
    auto value = diagnostics;
    value.autonomousStartRejected = heightStartRejected.load();
    value.release = releaseStatus.load();
    mutex.give();
    return value;
}

const char* releaseStatusName(ReleaseStatus status) {
    switch (status) {
        case ReleaseStatus::None: return "NONE";
        case ReleaseStatus::Pending: return "WAIT HEIGHT";
        case ReleaseStatus::OpenCommanded: return "OPEN COMMANDED";
        case ReleaseStatus::Superseded: return "SUPERSEDED";
        case ReleaseStatus::Cancelled: return "CANCELLED";
        case ReleaseStatus::TimedOut: return "TIMEOUT";
        case ReleaseStatus::SensorFault: return "SENSOR FAULT";
        case ReleaseStatus::NotReached: return "NOT REACHED";
    }
    return "UNKNOWN";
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
