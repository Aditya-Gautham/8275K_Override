#pragma once

#include "cascade/estimator.hpp"
#include "cascade/return_home.hpp"
#include "cascade/home_pid.hpp"
#include "robot/drive_bringup_config.hpp"

// Configuration for the active cascade subsystem.
namespace cascade_bringup {
inline constexpr auto motorPorts = drive_bringup::pending::cascadeMotorPorts;
inline constexpr auto cartridgeRpm = drive_bringup::pending::cascadeCartridgeRpm;
inline constexpr int rotationPort = drive_bringup::pending::cascadeRotationPort;
// Match latest main: P11/P12 reversed; P21 forward.
inline constexpr std::array<bool, 3> initialReversals {true, true, false};
inline constexpr int inputGearTeeth = 24;
inline constexpr int outputGearTeeth = 48;
inline constexpr double inputRevolutionsPerOutput = double(outputGearTeeth) / inputGearTeeth;
// Operator's three-point measurement 2026-10-17 on the rebuilt cascade
// (startup = fully down): 3.8 in at 0 deg, 16.9 in at -887.2 deg, 38 in at
// -2194.6 deg. P10 counts NEGATIVE while rising (externalSign = -1).
// The scale comes from the two upper points, because the bottom one sits
// inside the string-slack dead zone; the slack allowance is then whatever
// makes the mid point exact, and the bottom point lands on it too.
inline constexpr double bottomHeightIn = 3.8;
inline constexpr double midHeightIn = 16.9, midInputDegrees = 887.2;
inline constexpr double topHeightIn = 38.0, topInputDegrees = 2194.6;
inline constexpr double calibrationInputDeltaDegrees = topInputDegrees - midInputDegrees;
inline constexpr double calibrationHeightDeltaIn = topHeightIn - midHeightIn;
inline constexpr double inchesPerInputRevolution =
    calibrationHeightDeltaIn * 360.0 / calibrationInputDeltaDegrees; // 5.81 in/rev
// Slack/play allowance implied by the mid point: ~1.22 in of sensor travel
// before the carriage reads as moving.
inline constexpr double extensionCompensationIn =
    midInputDegrees / 360.0 * inchesPerInputRevolution - (midHeightIn - bottomHeightIn);
// Empirical P10-to-height scale already includes the gearing: do NOT divide by 2.
inline constexpr cascade_estimation::Config encoderConfig {-1, inchesPerInputRevolution, bottomHeightIn,
                                                          36000, 0, true, extensionCompensationIn};
// Driver R1 only: constant 12 V toward the final target, then QUICK PID at <=5 in remaining.
// Coarse PID fields are retained for generic tests/fallback, but bypassed by coarseVoltageMv=12000.
// QUICK P/I/D = 800/0/240; 2 V target-drive floor / 12 V cap. Physical tuning still required.
// Both stages aim at the same final height; autonomous settings below are unchanged.
inline constexpr cascade_home::PidConfig returnHomeConfig {encoderConfig.bottomHeightIn, 0.5,
                                                          700, 0, 200, 800, 12000, 50, 10000, 100, 0,
                                                          5.0, {800, 0, 240}, 2000, 12000};
// Opt-in scoring descent only: 6 V until the last 5 in above bottom, then the
// same QUICK PID (2 V target-drive minimum). Driver R1 remains unchanged.
inline constexpr cascade_home::PidConfig scoringLowerConfig = [] {
    auto config = returnHomeConfig;
    config.coarseVoltageMv = 6000;
    return config;
}();
// Autonomous height requests (startMoveToHeight): constant speed, no
// approach crawl. Raise at 70%, lower at 15%; HOLD brake mode (cascade.cpp)
// keeps the height once inside tolerance.
inline constexpr int AUTON_LIFT_RAISE_MV = 8400; // 70%
inline constexpr int AUTON_LIFT_LOWER_MV = 1800; // 15%
inline constexpr cascade_home::Config autonomousHeightConfig {encoderConfig.bottomHeightIn, 0.5, 0.0,
                                                             12000, 3000, 10000, 100,
                                                             AUTON_LIFT_RAISE_MV, AUTON_LIFT_LOWER_MV};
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
