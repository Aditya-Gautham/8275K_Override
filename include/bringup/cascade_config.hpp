#pragma once

#include "cascade/estimator.hpp"
#include "robot/drive_bringup_config.hpp"

namespace cascade_bringup {
inline constexpr auto motorPorts = drive_bringup::pending::cascadeMotorPorts;
inline constexpr auto cartridgeRpm = drive_bringup::pending::cascadeCartridgeRpm;
inline constexpr int rotationPort = drive_bringup::pending::cascadeRotationPort;
// Operator supplied: P12 opposite P11; P21 uses the same command sign as P11.
inline constexpr std::array<bool, 3> initialReversals {false, true, false};
inline constexpr int inputGearTeeth = 24;
inline constexpr int outputGearTeeth = 48;
inline constexpr double inputRevolutionsPerOutput = double(outputGearTeeth) / inputGearTeeth;
// P10 sign is raw sensor sign, NOT a verified upward-travel sign. No old geometry.
inline constexpr cascade_estimation::Config encoderConfig {1, 0, cascade_estimation::unavailable,
                                                          36000, 0, true};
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
