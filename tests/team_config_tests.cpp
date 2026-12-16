#include <cassert>
#include <cmath>
#include "robot/navigation_gate.hpp"
#include "subsystems/cascade_config.hpp"

int main() {
    assert((cfg::LEFT_MOTOR_PORTS == std::array<std::int8_t, 3>{-14, -16, -17}));
    assert((cfg::RIGHT_MOTOR_PORTS == std::array<std::int8_t, 3>{11, 13, 15}));
    assert(cfg::IMU_PORT == 2 && cfg::VERTICAL_POD_PORT == 12 && cfg::HORIZONTAL_POD_PORT == -18);
    assert(cfg::LEFT_TRACKING_MOTOR_PORTS[0] == -14 && cfg::LEFT_TRACKING_MOTOR_PORTS[1] == -17);
    assert(cfg::RIGHT_TRACKING_MOTOR_PORTS[0] == 11 && cfg::RIGHT_TRACKING_MOTOR_PORTS[1] == 15);
    assert(std::fabs(cfg::VERTICAL_POD_OFFSET - (-0.2f)) < 1e-6);
    assert(std::fabs(cfg::HORIZONTAL_POD_OFFSET - (-1.95f)) < 1e-6);
    assert(!robot::odometryConfigured() && !robot::wallResetsConfigured());
    assert(cfg::DRIVE_SCHEME == cfg::DriveScheme::SPLIT_ARCADE);
    assert(robot::odometryInputsConfigured() && !robot::odometryCalibrationConfigured());
    assert(!cfg::ODOMETRY_GEOMETRY_VALIDATED && !cfg::ODOMETRY_CALIBRATION_ENABLED);
    assert(!cfg::WALL_GEOMETRY_VALIDATED);
    for (const auto& sensor : cfg::DISTANCE_SENSORS) assert(sensor.port == 0);
    assert(cascade_bringup::validPorts());
    assert(cascade_bringup::rotationPort == 6);
    assert((cascade_bringup::initialReversals == std::array<bool, 3>{false, true, true}));
    assert(cascade_bringup::encoderConfig.inchesPerExternalRevolution > 0);
    assert(cascade_bringup::encoderConfig.bottomHeightIn == 6.5);
    assert(cascade_bringup::encoderConfig.externalSign == 1);
}
