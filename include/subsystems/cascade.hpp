#pragma once

#include <array>
#include <cstdint>

#include "cascade/estimator.hpp"
#include "cascade/manual_control.hpp"
#include "cascade/return_home.hpp"
namespace robot::subsystems { class ActiveToggle; }

// Active robot subsystem; namespace/API retained to avoid changing cascade behavior.
namespace cascade_bringup {
struct Diagnostics {
    cascade_manual::State control;
    cascade_estimation::CascadeState encoder;
    std::array<bool, 3> motorConnected {};
    double rawInputDegrees = cascade_estimation::unavailable;
    double relativeOutputDegrees = cascade_estimation::unavailable;
    bool rawInputValid = false;
    cascade_home::BottomContact bottomContact = cascade_home::BottomContact::Unavailable;
    cascade_home::State returnHome;
    cascade_home::State driverHeight;
    cascade_home::State autonomousIntakeHeight; // Separate from route-owned height moves.
    cascade_home::State autonomousHeight;
    double autonomousTargetIn = cascade_estimation::unavailable;
    bool autonomousStartRejected = false;
    bool autonomousReturningToBottom = false;
};
// Assume fully down. Main sampler also grants the toggle access to shared P20.
void initialize(robot::subsystems::ActiveToggle& toggle);
void updateDriverInputs(const cascade_manual::DriverInputs& inputs, bool returnHomeRequest = false);
// Nonblocking upward height request for driver assists only. Manual lift and B
// take priority; no queued retry after an override or mode change.
bool moveToHeightInDriver(double floorHeightIn);
// Snapshot before polling the claw; a later stop or explicit move invalidates it.
unsigned captureLiftGeneration();
bool canMoveToCarryHeightInAutonomous(unsigned captureGeneration); // Read-only ownership check.
// Optional, nonblocking assist. Rejected/skipped if the route or toggle owns
// the lift, and never retried. Only the sampler can command lift motors.
bool moveToCarryHeightInAutonomous(unsigned captureGeneration);
bool returnHomeActive(); // Atomic driver snapshot; no callback-owned mutex.
bool runBreakawayTest(); // Field-autonomous only; sampler owns ramp and PID commands.
struct HeightMoveOptions {
    double minVoltage = 0;  // Volts, magnitude while moving; never applied to a stop.
    double maxVoltage = 12; // Volts, per-request ceiling (not a requested speed).
};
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
bool heightMotionHealthy(); // Pending/running/completed, same request generation.
bool waitForHeight(); // False on replacement/timeout/fault/cancel/mode change; never re-starts.
void stop();
Diagnostics status();
const char* referenceName(cascade_estimation::ReferenceStatus reference);
} // namespace cascade_bringup
