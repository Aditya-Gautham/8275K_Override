#pragma once

#include <array>
#include <cstdint>

// Rebuilt hardware inventory; robot/config.hpp aliases this verified drive map.
namespace drive_bringup {
inline constexpr std::array<std::int8_t, 3> leftPorts {-14, -16, -17}; // front, middle, back
inline constexpr std::array<std::int8_t, 3> rightPorts {11, 13, 15};
inline constexpr std::array<const char*, 3> positions {"FRONT", "MIDDLE", "BACK"};
inline constexpr int throttleDeadband = 7;
inline constexpr int curveDeadband = 10;
inline constexpr int curveMinOutput = 10;
inline constexpr float curveGain = 1.019f;
inline constexpr std::uint32_t updateMs = 10;

// Team drivetrain geometry (measured on the Override drivetrain); manual
// arcade does not use it to estimate pose.
inline constexpr float trackWidthIn = 10.75f;
inline constexpr float wheelDiameterIn = 2.75f;
inline constexpr float wheelRpm = 450;
inline constexpr float horizontalDrift = 2;

constexpr int physicalPort(int port) { return port < 0 ? -port : port; }
constexpr bool validDrivePorts() {
    const std::array<int, 6> ports {
        physicalPort(leftPorts[0]), physicalPort(leftPorts[1]), physicalPort(leftPorts[2]),
        physicalPort(rightPorts[0]), physicalPort(rightPorts[1]), physicalPort(rightPorts[2])};
    for (unsigned i = 0; i < ports.size(); ++i) {
        if (ports[i] < 1 || ports[i] > 21) return false;
        for (unsigned j = 0; j < i; ++j) if (ports[i] == ports[j]) return false;
    }
    return true;
}
static_assert(validDrivePorts(), "Drive ports must be unique valid Smart Ports");

// New hardware inventory; previous geometry remains provisional.
namespace pending {
inline constexpr int imuPort = 9;
inline constexpr int radioPort = 8;
inline constexpr int horizontalPodPort = 18;
inline constexpr int verticalPodPort = 12;
inline constexpr int cascadeRotationPort = 6;
inline constexpr std::array<int, 3> cascadeMotorPorts {4, 19, 20};
inline constexpr std::array<int, 3> cascadeCartridgeRpm {600, 600, 200};
// Motorized claw: P3 motor, P2 absolute jaw angle.
inline constexpr int clawMotorPort = 3, clawMotorRpm = 200;
inline constexpr int clawRotationPort = 2;
inline constexpr double clawMotorWatts = 5.5;
// Startup reversals are configured separately in subsystems/cascade_config.hpp.
// Directions are compile-time only; cascade height uses its own measured scale.
// Intake/range ports remain unconfirmed. Wrist and old pneumatic claw are removed.
} // namespace pending
} // namespace drive_bringup
