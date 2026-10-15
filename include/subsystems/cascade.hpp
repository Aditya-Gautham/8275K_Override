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
    cascade_home::State autonomousHeight;
    double autonomousTargetIn = cascade_estimation::unavailable;
    bool autonomousStartRejected = false;
};
void initialize(); // Assume fully down; reset P10 position once, then reference the estimator.
void updateDriverInputs(const cascade_manual::DriverInputs& inputs, bool returnHomeRequest = false);
bool returnHomeActive(); // Atomic driver snapshot; no callback-owned mutex.
// Enabled-autonomous only. Nonblocking start for parallel lift/drive, followed
// by waitForHeight() before release. The persistent sampler owns motor outputs.
bool startMoveToHeight(double floorHeightIn, uint32_t timeoutMs = 10000);
bool heightMotionHealthy(); // Pending/running/completed, same request generation.
bool waitForHeight(); // False on timeout/fault/cancel/mode change; never re-starts.
// Blocking convenience retained for sequential routines.
bool moveToHeight(double floorHeightIn, uint32_t timeoutMs = 10000);
void stop();
Diagnostics status();
const char* referenceName(cascade_estimation::ReferenceStatus reference);
} // namespace cascade_bringup
