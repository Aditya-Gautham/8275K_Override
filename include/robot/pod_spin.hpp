#pragma once
#include <cmath>

/**
 * Pod offset measurement from a spin in place.
 *
 * LemLib's odometry assumes that while the robot only rotates, a tracking
 * wheel mounted `offset` from the rotation center rolls  -offset * angle
 * (angle in radians, clockwise positive). So after spinning through a known
 * angle:   offset = -(wheel travel) / angle.
 *
 * Unlike the X/Y pose, this does NOT cancel over a full turn: the wheel keeps
 * rolling the same way, so more turning only makes the number more accurate.
 * Physical drift of the robot adds (drift along the wheel) / angle of error,
 * about 0.16 in per inch of drift over one full turn.
 */
namespace pod_spin {
struct Sample {
    float verticalIn = 0, horizontalIn = 0; // TrackingWheel::getDistanceTraveled()
    float headingDeg = 0; // continuous, IMU-scale corrected, clockwise positive
    bool valid = false;
};
struct Result {
    bool valid = false;
    float turnedDeg = 0;
    float verticalOffset = 0, horizontalOffset = 0; // in, ready for config.hpp
};
inline constexpr float minTurnDeg = 90; // below this the division is too noisy to report

inline Result solve(const Sample& before, const Sample& after) {
    Result r;
    r.turnedDeg = after.headingDeg - before.headingDeg;
    if (!before.valid || !after.valid || !std::isfinite(r.turnedDeg) || std::fabs(r.turnedDeg) < minTurnDeg) return r;
    const float angle = r.turnedDeg * 3.14159265358979323846f / 180.0f;
    r.verticalOffset = -(after.verticalIn - before.verticalIn) / angle;
    r.horizontalOffset = -(after.horizontalIn - before.horizontalIn) / angle;
    r.valid = std::isfinite(r.verticalOffset) && std::isfinite(r.horizontalOffset);
    return r;
}
} // namespace pod_spin
