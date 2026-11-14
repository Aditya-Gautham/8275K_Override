#include "subsystems/cascade.hpp"
#include "subsystems/cascade_config.hpp"
#include "subsystems/claw.hpp"
#include <atomic>
#include <cmath>

#include "pros/device.hpp"
#include "pros/error.h"
#include "pros/misc.hpp"
#include "pros/motors.hpp"
#include "pros/rotation.hpp"
#include "pros/rtos.hpp"
#include "robot/mode.hpp"

extern robot::subsystems::Claw manualClaw; // Existing sole owner of valve H.

namespace cascade_bringup {
namespace {
// All ports stay positive. The pure controller applies independent voltage signs.
pros::Motor motors[3] {{motorPorts[0], pros::MotorGears::green},
                       {motorPorts[1], pros::MotorGears::red},
                       {motorPorts[2], pros::MotorGears::red}};
pros::Rotation rotation(rotationPort);
pros::Mutex mutex;
pros::Mutex heightRequestMutex; // Protect only request copies/phase publication, never lift travel.
cascade_manual::Controller control(initialReversals);
cascade_home::PidController returnHome(returnHomeConfig);
cascade_home::Controller autonomousHeight(autonomousHeightConfig);
cascade_home::PidController autonomousLower(scoringLowerConfig);
enum class HeightKind { FixedVoltage, LowerToBottom };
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
std::atomic<bool> manualEnabled{false}, manualUp{false}, manualDown{false}, homeRequested{false}, homeActive{false};
std::atomic<uint32_t> manualUpdated{0};
std::atomic<unsigned> manualEpoch{0};
cascade_estimation::Estimator estimator(encoderConfig);
Diagnostics diagnostics;
bool startupPositionZeroed = false; // one successful device reset per program run
bool returnCoastActive = false; // Sampler-owned, not tied to whether R1 is held.
std::array<pros::MotorBrake, 3> previousBrakeModes {
    pros::MotorBrake::hold, pros::MotorBrake::hold, pros::MotorBrake::hold};

bool autonomousEnabled() { return robot::autonomousEnabled(); } // field or SELECT-tab test run

void apply(const cascade_manual::State& state) {
    // Snapshot once at R1 return entry; restore before applying any exit/manual/
    // autonomous command. Every exit passes here through the sole output owner.
    const bool returning = returnHome.state().active() || autonomousLower.state().active();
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
    // Zero command uses COAST during R1, otherwise the restored mode (normally HOLD).
    // Nonzero PID commands, including opposing voltage for damping, are unchanged.
    for (unsigned i = 0; i < 3; ++i) {
        if (state.commandMv[i] == 0) motors[i].brake();
        else motors[i].move_voltage(state.commandMv[i]);
    }
}

void sample() {
    cascade_estimation::Inputs input;
    input.externalConnected = rotation.is_installed();
    if (input.externalConnected) {
        if (!startupPositionZeroed) {
            startupPositionZeroed = rotation.reset_position() == 1;
            // Read on the next sampling tick, not from a pre-reset cached frame.
            // Until reset succeeds the bottom reference remains pending.
        } else {
            const auto position = rotation.get_position(); // continuous centidegrees, not wrapped angle
            input.externalValid = position != PROS_ERR;
            if (input.externalValid) input.externalDegrees = position / 100.0;
        }
    }
    std::array<bool, 3> connected;
    for (unsigned i = 0; i < 3; ++i)
        connected[i] = pros::Device::get_plugged_type(motorPorts[i]) == pros::DeviceType::motor;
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
    diagnostics.relativeOutputDegrees = diagnostics.encoder.referenceValid ?
        diagnostics.encoder.externalDegrees / inputRevolutionsPerOutput : cascade_estimation::unavailable;
    const unsigned epoch = heightEpoch.load();
    if (observedEpoch != epoch) {
        observedEpoch = epoch;
        autonomousHeight.cancel(); autonomousLower.cancel(); returnHome.cancel(); control.stop();
        manualClaw.cancelAutomaticRelease(activeReleaseTicket);
        releaseStatus.finish(activeHeightEpoch, ReleaseStatus::Cancelled);
        activeReleaseTicket = 0;
        diagnostics.autonomousHeight = autonomousHeight.state();
        diagnostics.returnHome = returnHome.state();
    }
    bool request = false;
    const bool wasActive = autonomousHeight.state().active() || autonomousLower.state().active();
    // A new target may arrive while the old controller runs. Copy the complete
    // target/timeout/voltage snapshot together; never wait in the sampler.
    if (heightRequestMutex.take(0)) {
        request = heightPending.exchange(false);
        if (request) {
            activeHeightEpoch = requestedHeightEpoch.load();
            observedEpoch = activeHeightEpoch; // May have arrived after this tick's initial epoch read.
            activeKind = requestedKind.load();
            activeReleaseTicket = requestedReleaseTicket.load();
            activeReleaseHeight = requestedReleaseHeight.load();
            auto config = autonomousHeightConfig; // raise 70% / lower 15%: see cascade_config.hpp
            config.targetHeightIn = requestedHeight.load(); config.timeoutMs = requestedTimeout.load();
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
    if (request || wasActive) {
        const bool enabled = autonomousEnabled() && activeHeightEpoch == heightEpoch.load();
        if (activeKind == HeightKind::LowerToBottom)
            autonomousLower.update(input.timestampMs, enabled, false, request, diagnostics.encoder);
        else autonomousHeight.update(input.timestampMs, enabled, false, request, diagnostics.encoder);
        control.stop();
        diagnostics.autonomousHeight = activeKind == HeightKind::LowerToBottom ?
            autonomousLower.state() : autonomousHeight.state();
        if (diagnostics.autonomousHeight.active()) control.setVoltage(diagnostics.autonomousHeight.commandMv);
        diagnostics.control = control.state();
        // A mode/generation change between sampling and output must command zero.
        if (!autonomousEnabled() || activeHeightEpoch != heightEpoch.load()) {
            autonomousHeight.cancel(); autonomousLower.cancel(); control.stop();
            diagnostics.autonomousHeight = activeKind == HeightKind::LowerToBottom ?
                autonomousLower.state() : autonomousHeight.state();
            diagnostics.control = control.state();
        }
        apply(diagnostics.control);
    } else {
        const unsigned token = manualEpoch.load();
        cascade_manual::DriverInputs gated{manualEnabled.load() && token == heightEpoch.load() &&
            robot::driverEnabled() &&
            uint32_t(input.timestampMs - manualUpdated.load()) <= 50, manualUp.load(), manualDown.load()};
        returnHome.update(input.timestampMs, gated.enabled, gated.positive || gated.negative,
                          homeRequested.exchange(false), diagnostics.encoder);
        control.update(gated);
        if (returnHome.state().active()) control.setVoltage(returnHome.state().commandMv);
        if (token != heightEpoch.load() || !robot::driverEnabled()) {
            returnHome.cancel(); control.stop();
        }
        diagnostics.returnHome = returnHome.state(); diagnostics.control = control.state();
        apply(diagnostics.control);
    }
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
    diagnostics.returnHomeQuick = returnHome.stage() == cascade_home::PidStage::Quick;
    mutex.give();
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
    for (auto& motor : motors) motor.set_brake_mode(pros::MotorBrake::hold); // hold height at zero command
    stop();
    estimator.initializeAtBottom(); // start fully down; sampler resets P10 once before referencing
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
    if (!autonomousEnabled() || !std::isfinite(floorHeightIn) || !std::isfinite(static_cast<float>(floorHeightIn)) ||
        timeoutMs == 0 || timeoutMs > 10000 || raiseMv < 0 || raiseMv > 12000 ||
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
    if (!autonomousEnabled() || !heightEpoch.compare_exchange_strong(previous, previous + 1)) {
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
    if (autonomousEnabled() && heightEpoch.load() == token) return true;
    manualClaw.cancelAutomaticRelease(releaseTicket);
    releaseStatus.finish(token, ReleaseStatus::Cancelled);
    return false;
}
} // namespace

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
           heightFeedbackHealthy.load() && uint32_t(pros::millis() - heightFeedbackAt.load()) <= returnHomeConfig.maxFeedbackAgeMs &&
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
