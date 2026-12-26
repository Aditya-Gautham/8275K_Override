#pragma once

#include <array>
#include <cmath>
#include "cascade/estimator.hpp"
#include "cascade/manual_control.hpp"
#include "cascade/return_home.hpp"

namespace robot::subsystems {
struct CascadeStatus {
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

struct HeightMoveOptions {
    double minVoltage = 0;  // Volts, magnitude while moving; never applied to a stop.
    double maxVoltage = 12; // Volts, per-request ceiling (not a requested speed).
};

struct LowerToBottomOptions {
    double openClawBelowIn = cascade_estimation::unavailable; // Absolute height above the floor.
    double maxVoltage = 7; // Volts; caps descent and bottom seating for this request only.
    bool valid(double bottomHeightIn) const {
        return std::isfinite(openClawBelowIn) && openClawBelowIn > bottomHeightIn &&
               std::isfinite(maxVoltage) && maxVoltage >= 0.001 && maxVoltage <= 12;
    }
};
} // namespace robot::subsystems
