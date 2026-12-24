#pragma once

#include <atomic>
#include <optional>
#include "cascade/breakaway.hpp"
#include "pros/adi.hpp"
#include "pros/motors.hpp"
#include "pros/rotation.hpp"
#include "pros/rtos.hpp"
#include "robot/cascade_capture.hpp"
#include "subsystems/cascade_config.hpp"
#include "subsystems/cascade_types.hpp"

namespace robot { class Superstructure; }
namespace robot::subsystems {
class ActiveToggle;

// Owns the cascade motors, estimator, requests and persistent sampler.
// P20 is shared: the sampler is its only writer, including toggle commands.
class Cascade {
  public:
    Cascade();
    // Assume fully down. Main sampler also grants the toggle access to shared P20.
    void initialize(ActiveToggle& toggle);
    void updateDriverInputs(const cascade_manual::DriverInputs& inputs, bool returnHomeRequest = false);
    // Nonblocking upward height request for driver assists only. Manual lift and B
    // take priority; no queued retry after an override or mode change.
    bool moveToHeightInDriver(double floorHeightIn);
    // Snapshot before polling the claw; a later stop or explicit move invalidates it.
    unsigned captureLiftGeneration() const;
    bool canMoveToCarryHeightInAutonomous(unsigned captureGeneration) const; // Read-only ownership check.
    // Optional, nonblocking assist. Rejected/skipped if the route or toggle owns
    // the lift, and never retried. Only the sampler can command lift motors.
    bool moveToCarryHeightInAutonomous(unsigned captureGeneration);
    bool returnHomeActive() const; // Atomic driver snapshot; no callback-owned mutex.
    // One event per driver B return on contact, including if it starts on the switch.
    bool consumeDriverHomeContact();
    bool runBreakawayTest(); // Field-autonomous only; sampler owns ramp and PID commands.
    // Enabled-autonomous only. Nonblocking upward PID move. A target below the
    // current lift position does not drive down; use lowerToHeight() to lower
    // partway or returnToBottom() to go all the way down.
    // waitForHeight() waits for the accepted request's result without owning output.
    // A valid new request replaces the pending/running target on the next sampler
    // tick, with its own timeout and voltage options. Invalid requests leave it intact.
    // Per-move limits are in volts: moveToHeight(12, 1500, {.minVoltage = 2, .maxVoltage = 6}).
    bool moveToHeight(double floorHeightIn, uint32_t timeoutMs = 10000, HeightMoveOptions options = {});
    // Same down-and-seat controller as driver B. Leaves P3 alone. True means
    // queued, not that the bottom was reached. waitForHeight() also works here.
    bool returnToBottom(uint32_t timeoutMs = 5000);
    // Same switch and seating behavior, with the named voltage ceiling for this request.
    bool returnToBottom8V(uint32_t timeoutMs = 5000);
    bool returnToBottom6V(uint32_t timeoutMs = 5000);
    bool returnToBottom4V(uint32_t timeoutMs = 5000);
    // Enabled-autonomous only. Nonblocking DOWNWARD PID move to a height above the
    // bottom, e.g. from 12.5 down to 9 to set a pin on a goal. The mirror of
    // moveToHeight(): it never drives up, so a target at or above the lift's
    // current position completes at once. Targets below the bottom are held at the
    // bottom height; use returnToBottom() to seat on the switch for a pickup.
    // waitForHeight() works here too, and a new request replaces it as usual.
    bool lowerToHeight(double floorHeightIn, uint32_t timeoutMs = 10000, HeightMoveOptions options = {});
    bool heightMotionHealthy() const; // Pending/running/completed, same request generation.
    bool waitForHeight(); // False on replacement/timeout/fault/cancel/mode change; never re-starts.
    void stop();
    CascadeStatus status();
    static const char* referenceName(cascade_estimation::ReferenceStatus reference);

  private:
    friend class ActiveToggle;
    friend class ::robot::Superstructure;
    struct ClawRelease { double belowIn; uint32_t clawRequest; };
    struct DueClawRelease { unsigned liftEpoch; uint32_t clawRequest; };
    bool startScoringDescent(uint32_t timeoutMs, LowerToBottomOptions options, uint32_t clawRequest);
    std::optional<uint32_t> consumeClawRelease();
    bool routeOwnsLift() const;
    bool initialized_ = false;
    // All ports stay positive. Output commands apply the individual reversal signs.
    std::array<pros::Motor, 3> motors{{
        {cascade_config::motorPorts[0], pros::MotorGears::blue},
        {cascade_config::motorPorts[1], pros::MotorGears::blue},
        {cascade_config::motorPorts[2], pros::MotorGears::green},
    }};
    pros::Rotation rotation{cascade_config::rotationPort};
    pros::adi::DigitalIn bottomSwitch{cascade_config::bottomSwitchPort};
    ActiveToggle* activeToggle = nullptr;
    pros::Mutex mutex;
    pros::Mutex heightRequestMutex; // Protect only request copies/phase publication, never lift travel.
    std::optional<ClawRelease> requestedClawRelease_; // Under heightRequestMutex.
    std::optional<ClawRelease> activeClawRelease_; // Sampler-owned.
    std::optional<DueClawRelease> dueClawRelease_; // Under heightRequestMutex.
    cascade_manual::Controller control{cascade_config::initialReversals};
    cascade_home::SwitchReturnController returnHome{cascade_config::switchReturnConfig};
    cascade_home::PidController driverHeight{cascade_config::autonomousRaiseConfig};
    struct DriverHeightRequest { unsigned epoch; float targetIn; };
    std::optional<DriverHeightRequest> pendingDriverHeight; // guarded by heightRequestMutex
    // A fixed carry target needs only a generation token, not the height mutex.
    std::atomic<unsigned> pendingAutonomousIntake{0};
    cascade_home::PidController autonomousIntakeHeight;
    cascade_home::PidController autonomousHeight{cascade_config::autonomousRaiseConfig};
    cascade_home::SwitchReturnController autonomousReturn{cascade_config::switchReturnConfig};
    // Estimated ceiling inside the characterized mid-travel band, not a physical end stop.
    cascade_breakaway::Controller breakaway{cascade_config::bottomHeightIn, 37.5, cascade_config::breakawayTransferConfig};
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
    cascade_estimation::Estimator estimator{cascade_config::encoderConfig};
    CascadeStatus diagnostics;
    bool startupPositionZeroed = false; // one successful device reset per program run
    std::array<uint32_t, 3> commandWriteUs{};
    std::array<bool, 3> commandWriteOk{};
    uint32_t lastCaptureDiagnosticsMs = 0;
    bool haveCaptureDiagnostics = false;
    cascade_capture::Sample captureDiagnostics;
    std::optional<pros::Task> sampler_;

    static bool heightEnabled(HeightKind kind);
    cascade_home::State breakawayHeightState();
    cascade_home::State autonomousLiftState();
    void apply(const cascade_manual::State& state);
    void sample();
    void sampleTask();
    bool startHeightRequest(double floorHeightIn, uint32_t timeoutMs, int minVoltageMv, int maxVoltageMv,
                            HeightKind kind = HeightKind::RaisePid, std::optional<ClawRelease> release = {});
};
} // namespace robot::subsystems
