#pragma once

#include "cascade/estimator.hpp"
#include "cascade/return_home.hpp"
#include "robot/drive_bringup_config.hpp"

// Configuration for the active cascade subsystem.
namespace cascade_bringup {
inline constexpr auto motorPorts = drive_bringup::pending::cascadeMotorPorts;
inline constexpr auto cartridgeRpm = drive_bringup::pending::cascadeCartridgeRpm;
inline constexpr int rotationPort = drive_bringup::pending::cascadeRotationPort;
// Operator supplied 2026-10-17: P11 and P12 reversed, P21 forward (P11 was
// re-mounted and now runs the other way).
inline constexpr std::array<bool, 3> initialReversals {true, true, false};
inline constexpr int inputGearTeeth = 24;
inline constexpr int outputGearTeeth = 48;
inline constexpr double inputRevolutionsPerOutput = double(outputGearTeeth) / inputGearTeeth;
// Operator's two-point measurement: P10 255.8 -> 1598.4 deg, height 6 -> 38 in.
// Only the difference sets scale; absolute sensor readings are never startup offsets.
inline constexpr double calibrationInputDeltaDegrees = 1598.4 - 255.8;
inline constexpr double calibrationHeightDeltaIn = 38.0 - 6.0;
inline constexpr double inchesPerInputRevolution =
    calibrationHeightDeltaIn * 360.0 / calibrationInputDeltaDegrees;
// P10 increased while rising. No modeled reversal backlash.
// Retained default: 2-inch string-slack/cascade-play allowance. The operator
// reported estimates about 2 inches high and confirmed this correction worked.
// Combined empirical allowance; individual sources of lost travel were not measured.
inline constexpr double extensionCompensationIn = 2.0;
// Empirical P10-to-height scale already includes the gearing: do NOT divide by 2.
inline constexpr cascade_estimation::Config encoderConfig {1, inchesPerInputRevolution, 6.0,
                                                          36000, 0, true, extensionCompensationIn};
// Provisional macro voltages; physical coast-down accuracy must be tested.
inline constexpr cascade_home::Config returnHomeConfig {encoderConfig.bottomHeightIn, 0.5, 3.0,
                                                       12000, 3000, 10000, 100};
constexpr bool validPorts() {
    const std::array<int, 13> ports {
        drive_bringup::physicalPort(drive_bringup::leftPorts[0]),
        drive_bringup::physicalPort(drive_bringup::leftPorts[1]),
        drive_bringup::physicalPort(drive_bringup::leftPorts[2]),
        drive_bringup::physicalPort(drive_bringup::rightPorts[0]),
        drive_bringup::physicalPort(drive_bringup::rightPorts[1]),
        drive_bringup::physicalPort(drive_bringup::rightPorts[2]),
        motorPorts[0], motorPorts[1], motorPorts[2], rotationPort,
        drive_bringup::pending::imuPort, drive_bringup::pending::horizontalPodPort,
        drive_bringup::pending::verticalPodPort};
    for (unsigned i = 0; i < ports.size(); ++i) {
        if (ports[i] < 1 || ports[i] > 21) return false;
        for (unsigned j = 0; j < i; ++j) if (ports[i] == ports[j]) return false;
    }
    return true;
}
static_assert(validPorts(), "Cascade device ports conflict with the rebuilt robot map");
} // namespace cascade_bringup
