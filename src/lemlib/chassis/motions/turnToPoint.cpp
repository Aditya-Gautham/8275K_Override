#include <cmath>
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/util.hpp"
#include "robot/telemetry.hpp"

/**
 * turnToPoint is an in-place turn, so the bearing to the point is fixed for
 * the whole motion. Compute it once and delegate to turnToHeading, which is
 * the motion the motion runner owns (worker thread, output ownership, RESULTS
 * row). The old standalone loop wrote the drive motors directly and was zeroed
 * every 5 ms by the runner's output task, so it never moved the robot.
 */
void lemlib::Chassis::turnToPoint(float x, float y, int timeout, TurnToPointParams params, bool async) {
    tlm::target(x, y, NAN); // telemetry: what this motion is aiming at
    const Pose pose = getPose();
    float target = radToDeg(float(M_PI_2) - std::atan2(y - pose.y, x - pose.x));
    if (!params.forwards) target += 180; // back of the robot faces the point
    target = std::fmod(std::fmod(target, 360.0f) + 360.0f, 360.0f);

    TurnToHeadingParams heading;
    heading.direction = params.direction;
    heading.maxSpeed = params.maxSpeed;
    heading.minSpeed = params.minSpeed;
    heading.earlyExitRange = params.earlyExitRange;
    heading.pidSelector = params.shortTurn ? 1 : params.pidSelector; // shortTurn: backward compatibility
    turnToHeading(target, timeout, heading, async);
}
