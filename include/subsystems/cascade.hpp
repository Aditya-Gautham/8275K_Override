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
};
void initialize(); // Assume fully down; reset P10 position once, then reference the estimator.
void updateDriverInputs(const cascade_manual::DriverInputs& inputs, bool returnHomeRequest = false);
void stop();
Diagnostics status();
const char* referenceName(cascade_estimation::ReferenceStatus reference);
} // namespace cascade_bringup
