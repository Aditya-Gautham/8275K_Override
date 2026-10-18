#include <cmath>
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/util.hpp"

// Adapted from the team's b579803 turnToPoint adapter. Preserve LemLib's
// clockwise-positive bearing and reverse-facing convention, but delegate to
// the owned turn controller: no competing motor writer or temporary async task.
void lemlib::Chassis::turnToPoint(float x, float y, int timeout, TurnToPointParams params, bool async) {
    const Pose pose = getPose();
    float target = NAN;
    if (std::isfinite(x) && std::isfinite(y) && std::isfinite(pose.x) && std::isfinite(pose.y)) {
        target = radToDeg(float(M_PI_2) - std::atan2(y - pose.y, x - pose.x));
        if (!params.forwards) target += 180; // Rear of the robot faces the point.
        target = std::fmod(std::fmod(target, 360.0f) + 360.0f, 360.0f);
    }

    TurnToHeadingParams heading;
    heading.direction = params.direction;
    heading.maxSpeed = params.maxSpeed;
    heading.minSpeed = params.minSpeed;
    heading.earlyExitRange = params.earlyExitRange;
    heading.pidSelector = params.shortTurn ? 1 : params.pidSelector;
    // Keep aiming at the point while turning: a chained turn starts with the
    // robot still rolling, and a bearing fixed at the start would be stale by
    // the end. `target` above is only the starting bearing (logged/validated).
    heading.aimAtPoint = true;
    heading.aimX = x;
    heading.aimY = y;
    heading.aimForwards = params.forwards;
    // Inside an autonomous script this is synchronous, with a RESULTS row,
    // bounded lock ownership, sensor checks and disable/cancellation handling.
    turnToHeading(target, timeout, heading, async);
}
