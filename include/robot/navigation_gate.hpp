#pragma once

#include <cmath>
#include "robot/config.hpp"

namespace robot {
// Configuration checks are separate from device-health checks in main.cpp.
inline bool odometryInputsConfigured() {
    return std::isfinite(cfg::VERTICAL_POD_OFFSET) && std::isfinite(cfg::HORIZONTAL_POD_OFFSET) &&
        cfg::POD_WHEEL_DIAMETER > 0;
}
inline bool odometryConfigured() {
    return cfg::ODOMETRY_GEOMETRY_VALIDATED && odometryInputsConfigured();
}
inline bool odometryCalibrationConfigured() {
    return cfg::ODOMETRY_CALIBRATION_ENABLED && cfg::PODS_INSTALLED && odometryInputsConfigured();
}
inline bool wallResetsConfigured() {
    if (!cfg::WALL_GEOMETRY_VALIDATED) return false;
    for (const auto& sensor : cfg::DISTANCE_SENSORS)
        if (sensor.port > 0 && std::isfinite(sensor.x) && std::isfinite(sensor.y) &&
            std::isfinite(sensor.angle) && std::isfinite(sensor.height)) return true;
    return false;
}
} // namespace robot
