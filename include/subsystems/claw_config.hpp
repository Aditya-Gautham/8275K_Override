#pragma once

#include "robot/drive_bringup_config.hpp"
#include "subsystems/claw_position_pid.hpp"

namespace robot::subsystems {
struct ClawCloseOptions {
    bool liftAssist = true;
    // Use the configured full closing voltage throughout this auton close.
    bool fullVoltage = false;
};

// Claw hardware, jaw targets and controller tuning live together here.
struct ClawConfig {
    int port = drive_bringup::pending::clawMotorPort;
    bool reversed = true; // Logical positive voltage closes the jaw.
    int rotationPort = drive_bringup::pending::clawRotationPort;
    int openAngleCdeg = -7000; // 290 degrees on the absolute sensor.
    int matchloadAngleCdeg = 0;
    int openToleranceCdeg = 500; // ±5 degrees.
    int matchloadToleranceCdeg = 250; // 5-degree-wide band.
    int maxTravelMv = 6000; // Open and matchload PID ceiling.
    int closeVoltageMv = 12000;
    int closeCurrentLimitMa = 1000; // Software threshold; does not change the motor's onboard limit.
    int limitedCloseVoltageMv = 3000;
    claw_pid::Config pid{
        .kp = 110,  // mV/degree
        .ki = 0,   // mV/(degree * second)
        .kd = 2,   // mV/(degree/second)
        .maxIntegralMv = 900,
        .settleSpeedDegPerSec = 12,
        .velocityFilterMs = 30,
        .settleMs = 100,
        .timeoutMs = 2500, // Open and matchload only.
        .maxSampleGapMs = 50,
    };
};
} // namespace robot::subsystems
