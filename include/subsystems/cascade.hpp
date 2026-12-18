#pragma once

#include <array>
#include <cstdint>

#include "cascade/estimator.hpp"
#include "cascade/manual_control.hpp"
#include "cascade/return_home.hpp"
#include "cascade/height_release.hpp"
#include "cascade/toggle_color.hpp"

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
    toggle_color::Color toggleObserved = toggle_color::Color::Unknown;
    toggle_color::Phase togglePhase = toggle_color::Phase::Idle;
    double toggleHueDeg = cascade_estimation::unavailable;
    double toggleSaturation = cascade_estimation::unavailable;
    int toggleProximity = -1;
    cascade_home::State returnHome;
    cascade_home::State autonomousHeight;
    double autonomousTargetIn = cascade_estimation::unavailable;
    bool autonomousStartRejected = false;
    bool autonomousLowerToBottom = false;
    ReleaseStatus release = ReleaseStatus::None;
    double releaseHeightIn = cascade_estimation::unavailable;
};
void initialize(); // Assume fully down; reset P10 position once, then reference the estimator.
void updateDriverInputs(const cascade_manual::DriverInputs& inputs, bool returnHomeRequest = false);
bool returnHomeActive(); // Atomic driver snapshot; no callback-owned mutex.
bool runBreakawayTest(); // Field-autonomous only; sampler owns ramp and PID commands.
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
struct LowerToBottomOptions {
    // Absolute floor height, not extension; strictly below fires one open.
    // Must exceed bottom + stop tolerance so it is reachable before stopping.
    double openClawBelowIn = cascade_estimation::unavailable;
};
// Nonblocking scoring descent: 8 V, then QUICK PID (2 V minimum) in the last
// 5 in above bottom. Open once below the threshold and keep lowering to bottom.
// COAST during this request, restore prior braking on exit. Never raises.
bool startLowerToBottom(uint32_t timeoutMs, LowerToBottomOptions options);
ReleaseStatus clawReleaseStatus();
const char* releaseStatusName(ReleaseStatus status);
// Wait until this request's claw-open command reaches the valve writer, not
// piston arrival or lift bottom. A following lift stop cannot revoke that open.
// False on supersession, cancellation, timeout, sensor fault or missed threshold.
bool waitForClawRelease();
bool heightMotionHealthy(); // Pending/running/completed, same request generation.
bool waitForHeight(); // False on replacement/timeout/fault/cancel/mode change; never re-starts.
// Blocking convenience retained for sequential routines.
bool moveToHeight(double floorHeightIn, uint32_t timeoutMs = 10000, HeightMoveOptions options = {});
void stop();
Diagnostics status();
const char* referenceName(cascade_estimation::ReferenceStatus reference);
} // namespace cascade_bringup
