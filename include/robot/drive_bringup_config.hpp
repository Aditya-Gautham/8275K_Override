#pragma once

#include <array>
#include <cstdint>

// Rebuilt hardware inventory; robot/config.hpp aliases this verified drive map.
namespace drive_bringup {
inline constexpr std::array<std::int8_t, 3> leftPorts {-1, -4, -3};
inline constexpr std::array<std::int8_t, 3> rightPorts {7, 9, 8};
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

// Hardware inventory: the cascade adapter now owns P10/P11/P12/P21.
// IMU and tracking pods now have objects, but navigation activation awaits calibration.
namespace pending {
inline constexpr int imuPort = 2;
inline constexpr int horizontalPodPort = 5;
inline constexpr int verticalPodPort = 6;
inline constexpr int cascadeRotationPort = 16;
inline constexpr std::array<int, 3> cascadeMotorPorts {11, 12, 21};
inline constexpr std::array<int, 3> cascadeCartridgeRpm {200, 100, 100};
// Startup reversals are configured separately in subsystems/cascade_config.hpp.
// Directions are compile-time only; cascade height uses its own measured scale.
// Intake/range ports remain unconfirmed. Wrist is removed; manual claw uses ADI H.
} // namespace pending
} // namespace drive_bringup
