#pragma once

#include <array>
#include <cstdint>

#include "cascade/estimator.hpp"
#include "cascade/manual_control.hpp"
#include "cascade/return_home.hpp"

// Active robot subsystem; namespace/API retained to avoid changing cascade behavior.
namespace cascade_bringup {
struct Diagnostics {
    cascade_manual::State control;
    cascade_estimation::CascadeState encoder;
    std::array<bool, 3> motorConnected {};
    double rawInputDegrees = cascade_estimation::unavailable;
    double relativeOutputDegrees = cascade_estimation::unavailable;
    bool rawInputValid = false;
    cascade_home::State returnHome;
    bool returnHomeQuick = false; // Read-only phase label; not a second motion request.
    cascade_home::State autonomousHeight;
    double autonomousTargetIn = cascade_estimation::unavailable;
    bool autonomousStartRejected = false;
};
void initialize(); // Assume fully down; reset P10 position once, then reference the estimator.
void updateDriverInputs(const cascade_manual::DriverInputs& inputs, bool returnHomeRequest = false);
bool returnHomeActive(); // Atomic driver snapshot; no callback-owned mutex.
struct HeightMoveOptions {
    double minVoltage = 0;  // Volts, magnitude while moving; never applied to a stop.
    double maxVoltage = 12; // Volts, per-request ceiling (not a requested speed).
};
// Enabled-autonomous only. Nonblocking start for parallel lift/drive, followed
// by waitForHeight() before release. The persistent sampler owns motor outputs.
// A valid new request replaces the pending/running target on the next sampler
// tick, with its own timeout and voltage options. Invalid requests leave it intact.
// raiseMv > 0 overrides the config's raise speed for this request only
// (lowering keeps AUTON_LIFT_LOWER_MV). Rejected outside 0..12000.
bool startMoveToHeight(double floorHeightIn, uint32_t timeoutMs = 10000, int raiseMv = 0);
// Named per-move limits, in volts, for either direction. No change to exit bands.
// Example: startMoveToHeight(12, 1500, {.minVoltage = 2, .maxVoltage = 6});
// Omit options for defaults; use HeightMoveOptions{} for explicit empty options.
bool startMoveToHeight(double floorHeightIn, uint32_t timeoutMs, HeightMoveOptions options);
// Same request at 100% raise speed: e.g. startRaiseFullSpeed(20) runs the
// lift up at 12 V until the estimator reads 20 in off the ground, then holds.
// Expect an inch or so of coast past the target at this speed.
bool startRaiseFullSpeed(double floorHeightIn, uint32_t timeoutMs = 10000);
bool heightMotionHealthy(); // Pending/running/completed, same request generation.
bool waitForHeight(); // False on replacement/timeout/fault/cancel/mode change; never re-starts.
// Blocking convenience retained for sequential routines.
bool moveToHeight(double floorHeightIn, uint32_t timeoutMs = 10000, HeightMoveOptions options = {});
void stop();
Diagnostics status();
const char* referenceName(cascade_estimation::ReferenceStatus reference);
} // namespace cascade_bringup
