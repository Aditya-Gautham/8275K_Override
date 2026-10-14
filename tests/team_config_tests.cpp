#include <cassert>
#include <cmath>
#include "robot/navigation_gate.hpp"
#include "subsystems/cascade_config.hpp"

int main() {
    assert((cfg::LEFT_MOTOR_PORTS == std::array<std::int8_t, 3>{-1, -4, -3}));
    assert((cfg::RIGHT_MOTOR_PORTS == std::array<std::int8_t, 3>{7, 9, 8}));
    assert(cfg::IMU_PORT == 2 && cfg::VERTICAL_POD_PORT == 6 && cfg::HORIZONTAL_POD_PORT == -5);
    assert(cfg::LEFT_TRACKING_MOTOR_PORTS[0] == -1 && cfg::LEFT_TRACKING_MOTOR_PORTS[1] == -3);
    assert(cfg::RIGHT_TRACKING_MOTOR_PORTS[0] == 7 && cfg::RIGHT_TRACKING_MOTOR_PORTS[1] == 8);
    assert(robot::odometryConfigured() && !robot::wallResetsConfigured());
    assert(cfg::DRIVE_SCHEME == cfg::DriveScheme::SPLIT_ARCADE);
    assert(cfg::VERTICAL_POD_OFFSET == 0.0f && cfg::HORIZONTAL_POD_OFFSET == -2.125f);
    assert(robot::odometryInputsConfigured() && robot::odometryCalibrationConfigured());
    assert(cfg::ODOMETRY_GEOMETRY_VALIDATED && !cfg::WALL_GEOMETRY_VALIDATED);
    for (const auto& sensor : cfg::DISTANCE_SENSORS) assert(sensor.port == 0);
    assert(cascade_bringup::validPorts());
    assert((cascade_bringup::initialReversals == std::array<bool, 3>{false, true, false}));
    assert(cascade_bringup::encoderConfig.inchesPerExternalRevolution > 0);
    assert(cascade_bringup::encoderConfig.bottomHeightIn == 6);
}
