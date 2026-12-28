#pragma once

#include "cascade/estimator.hpp"
#include "cascade/return_home.hpp"
#include "cascade/home_pid.hpp"
#include "cascade/home_lqr.hpp"
#include "robot/drive_bringup_config.hpp"
#include "subsystems/active_toggle_config.hpp"

// Configuration for the active cascade subsystem.
namespace robot::subsystems::cascade_config {
inline constexpr auto motorPorts = drive_bringup::pending::cascadeMotorPorts;
inline constexpr auto cartridgeRpm = drive_bringup::pending::cascadeCartridgeRpm;
inline constexpr int rotationPort = drive_bringup::pending::cascadeRotationPort;
// Current operator-selected directions: P4 forward; P19/P20 reversed.
inline constexpr std::array<bool, 3> initialReversals {false, true, true};
inline constexpr std::array<double, 3> motorWatts {11, 11, 5.5};
inline constexpr unsigned halfMotorIndex = 2; // P20, 5.5 W, 200 RPM.
static_assert(motorPorts[halfMotorIndex] == 20 && cartridgeRpm[halfMotorIndex] == 200);
inline constexpr std::uint8_t bottomSwitchPort = 'H';
inline constexpr bool bottomSwitchPressedHigh = true; // VEX digital switch, normally open
inline constexpr int inputGearTeeth = 24;
inline constexpr int outputGearTeeth = 48;
inline constexpr double inputRevolutionsPerOutput = double(outputGearTeeth) / inputGearTeeth;
// P6 and ruler, IMG_1988 fit (checked on IMG_1989), relative to fully-down startup.
// Keep the upper ruler fit and blend it to the updated 6.0 in reference at
// startup zero. Signed travel below zero remains visible for diagnostics.
inline constexpr double bottomHeightIn = 6.0;
inline constexpr double inchesPerInputDegree = 0.019684349887186474;
inline constexpr double engagedHeightInterceptIn = 2.133781634063642;
inline constexpr double inchesPerInputRevolution = 360.0 * inchesPerInputDegree;
inline constexpr double extensionCompensationIn = bottomHeightIn - engagedHeightInterceptIn;
inline constexpr double nearBottomJoinDegrees = 375.209991;
inline constexpr double nearBottomInchesPerDegree =
    inchesPerInputDegree - extensionCompensationIn / nearBottomJoinDegrees;
static_assert(nearBottomInchesPerDegree > 0, "Cascade height must increase with shaft angle");
// The original ruler comparisons gave 1.075 in; use the low end of the
// latest reported 1.25–2 in under-reading for the additional adjustment.
inline constexpr double compensationReductionIn = 1.075 + 1.25;
// Widen the ramp so the adjustment never exceeds the original subtraction.
inline constexpr double compensationReductionFullDegrees = 240.0;
static_assert(compensationReductionIn <= extensionCompensationIn &&
              compensationReductionIn * nearBottomJoinDegrees <=
                  extensionCompensationIn * compensationReductionFullDegrees,
              "Cascade compensation must remain a subtraction");
// The empirical scale already includes the gearing; don't divide by 2.
inline constexpr cascade_estimation::Config encoderConfig {1, inchesPerInputRevolution, bottomHeightIn,
                                                          36000, 0, true, extensionCompensationIn,
                                                          nearBottomJoinDegrees, compensationReductionIn,
                                                          compensationReductionFullDegrees};
// Encoder-only Y baseline, retained for host comparison. Fitted descent tau=40.23 ms
// at 10 ms, with Q=diag(1.15,.0125), R=.004 on the virtual speed request.
inline constexpr cascade_home::LqrConfig returnHomeConfig {
    .targetHeightIn = bottomHeightIn,
    .toleranceIn = 0.35,
    .kHeight = 14.378789,
    .kVelocity = 1.064141,
    .downSpeedsIps = {45.021132, 60.133129, 75.898216},
};
static_assert(0 < returnHomeConfig.downSpeedsIps[0] &&
              returnHomeConfig.downSpeedsIps[0] < returnHomeConfig.downSpeedsIps[1] &&
              returnHomeConfig.downSpeedsIps[1] < returnHomeConfig.downSpeedsIps[2],
              "Cascade LQR voltage conversion requires a strictly increasing speed fit");
inline constexpr cascade_home::SwitchReturnConfig switchReturnConfig {
    .bottomIn = bottomHeightIn, .downMv = 11000, .seatMv = 8000, .seatMs = 200,
};
// Per-request switch return ceilings, in millivolts.
inline constexpr int returnVoltage8V = 8000;
inline constexpr int returnVoltage6V = 6000;
inline constexpr int returnVoltage4V = 4000;
// Archived switch LQR for host replay or future autonomous work. Driver B
// uses switchReturnConfig; no competition routine calls this LQR.
inline constexpr auto switchHomeConfig = [] {
    auto config = returnHomeConfig;
    config.kHeight = 18.749858;    // Q = diag(2, .0125), R = .004
    config.kVelocity = 1.141837;
    config.homing = {.enabled = true, .marginIn = 1.4, .approachDecelIps2 = 110, .nearBottomDecelIps2 = 2.0,
                     .lookaheadS = .040, .maxReferenceErrorIn = 1.25, .noProgressMs = 70};
    return config;
}();
// Host comparison against the last tested Y PID; not a second live controller.
inline constexpr cascade_home::PidConfig driverReturnPidBaseline {
    .targetHeightIn = bottomHeightIn,
    .toleranceIn = 0.35,
    .kP = 1200,
    .kD = 120,
    .maxVoltageMv = 12000,
    .timeoutMs = 5000,
    .descentOnly = true,
};
// Upward PID tuning: the 20-inch test stopped at 19 inches with P = 2000 mV/in.
inline constexpr auto autonomousRaiseConfig = [] {
    auto config = driverReturnPidBaseline;
    config.kP = 2500;
    config.descentOnly = false;
    config.ascentOnly = true;
    return config;
}();
// Downward-only autonomous move to a height above the bottom (lowerToHeight):
// the last tested descent PID as it is. It never drives up, so a target at or
// above the lift completes at once instead of raising.
inline constexpr cascade_home::PidConfig autonomousLowerConfig = driverReturnPidBaseline;
static_assert(autonomousLowerConfig.descentOnly && !autonomousLowerConfig.ascentOnly,
              "lowerToHeight must never command the lift upward");
inline constexpr double intakeCarryHeightIn = 10; // Autonomous carry height above the floor.
inline constexpr double driverCarryHeightIn = 10; // Driver carry height above the floor.
inline constexpr uint32_t driverCarryDelayMs = 200; // After the first valid claw current trip.
inline constexpr uint32_t intakeCarryDelayMs = 200; // Autonomous delay after the first valid claw current trip.
inline constexpr uint32_t intakeCarryTimeoutMs = 1500;
// Keep the characterization routine's upward transfer tuning independent of driver homing.
inline constexpr cascade_home::PidConfig breakawayTransferConfig {
    .toleranceIn = 0.35,
    .kP = 800,
    .kD = 120,
    .timeoutMs = 5000,
};
// Historical profiles for host replay and regression tests; not live firmware.
inline constexpr cascade_home::PidConfig scoringLowerConfig {encoderConfig.bottomHeightIn, 0.5,
                                                             700, 0, 200, 800, 12000, 50, 10000, 100, 0,
                                                             5.0, {800, 0, 240}, 2000, 6000};
// Fixed-voltage model of the legacy height moves used in archived runs.
inline constexpr int AUTON_LIFT_RAISE_MV = 8400; // 70%
inline constexpr int AUTON_LIFT_LOWER_MV = 1800; // 15%
inline constexpr cascade_home::Config autonomousHeightConfig {encoderConfig.bottomHeightIn, 0.5, 0.0,
                                                             12000, 3000, 10000, 100,
                                                             AUTON_LIFT_RAISE_MV, AUTON_LIFT_LOWER_MV};
constexpr bool validPorts() {
    constexpr auto opticalPort = robot::subsystems::active_toggle_config::opticalPort;
    const std::array<int, 16> ports {
        drive_bringup::physicalPort(drive_bringup::leftPorts[0]),
        drive_bringup::physicalPort(drive_bringup::leftPorts[1]),
        drive_bringup::physicalPort(drive_bringup::leftPorts[2]),
        drive_bringup::physicalPort(drive_bringup::rightPorts[0]),
        drive_bringup::physicalPort(drive_bringup::rightPorts[1]),
        drive_bringup::physicalPort(drive_bringup::rightPorts[2]),
        motorPorts[0], motorPorts[1], motorPorts[2], rotationPort,
        drive_bringup::pending::imuPort, drive_bringup::pending::horizontalPodPort,
        drive_bringup::pending::verticalPodPort, drive_bringup::pending::clawMotorPort,
        drive_bringup::pending::clawRotationPort, drive_bringup::pending::radioPort};
    if (opticalPort < 0 || opticalPort > 21) return false;
    for (unsigned i = 0; i < ports.size(); ++i) {
        if (ports[i] < 1 || ports[i] > 21) return false;
        if (ports[i] == opticalPort) return false;
        for (unsigned j = 0; j < i; ++j) if (ports[i] == ports[j]) return false;
    }
    return true;
}
static_assert(validPorts(), "Cascade device ports conflict with the rebuilt robot map");
} // namespace robot::subsystems::cascade_config
