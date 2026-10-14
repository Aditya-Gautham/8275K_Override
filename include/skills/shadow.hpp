#pragma once

#include <cstdint>
#include "skills/ekf.hpp"

namespace skills_localization::shadow {
enum class Status { WaitingForOdometry, Predicting, Correcting, SensorFault };
struct Snapshot {
    Estimate estimate;
    Status status = Status::WaitingForOdometry;
    std::uint32_t updatedMs = 0;
    unsigned usableRanges = 0;
};
void start(); // one read-only 10 ms task; no motor or LemLib pose writes
Snapshot snapshot();
// Explicit known-start/reset notification, for future route integration.
// Does not move the robot or reset any hardware. A fault remains latched until
// an explicit reset/restart: missed motion must not silently become trusted.
void reset(Pose absoluteStart);
} // namespace skills_localization::shadow
