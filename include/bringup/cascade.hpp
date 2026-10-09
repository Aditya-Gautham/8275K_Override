#pragma once

#include <array>
#include <cstdint>

#include "cascade/estimator.hpp"
#include "cascade/manual_control.hpp"

namespace cascade_bringup {
struct Diagnostics {
    cascade_manual::State control;
    cascade_estimation::CascadeState encoder;
    std::array<bool, 3> motorConnected {};
    double rawInputDegrees = cascade_estimation::unavailable;
    double relativeOutputDegrees = cascade_estimation::unavailable;
    bool rawInputValid = false;
    std::uint32_t droppedCaptures = 0;
};
void initialize(); // Start fully down with taut string; startup flags are unverified.
void updateDriverInputs(const cascade_manual::DriverInputs& inputs);
void stop();
Diagnostics status();
const char* referenceName(cascade_estimation::ReferenceStatus reference);
} // namespace cascade_bringup
