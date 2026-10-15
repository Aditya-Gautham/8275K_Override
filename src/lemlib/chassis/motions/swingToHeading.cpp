#include <cmath>
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/timer.hpp"
#include "lemlib/util.hpp"
#include "robot/motion_runner.hpp"
#include "main.h"

// LemLib swing geometry/PID retained; the persistent runner owns locks and
// all motor/brake writes, including holding the stationary side.
void lemlib::Chassis::swingToHeading(float theta, DriveSide lockedSide, int timeout,
                                    SwingToHeadingParams params, bool async) {
    params.minSpeed = std::abs(params.minSpeed);
    if (motiontest::directScriptCall()) {
        motiontest::MotionRequest request;
        request.kind = motiontest::Kind::Swing; request.target = {0,0,theta}; request.timeoutMs = timeout;
        request.maxSpeed = params.maxSpeed; request.minSpeed = params.minSpeed;
        request.earlyExitRange = params.earlyExitRange;
        request.lockedSide = lockedSide == DriveSide::LEFT ? 0 : lockedSide == DriveSide::RIGHT ? 1 : -1;
        request.direction = params.direction == AngularDirection::CW_CLOCKWISE ? 1 :
            params.direction == AngularDirection::CCW_COUNTERCLOCKWISE ? 2 : 0;
        motiontest::runScriptMotion(request);
        return;
    }
    if (async || !motiontest::allowed()) { motiontest::finish(motiontest::Exit::Cancelled); return; }
    if (!this->requestMotionStartBounded()) { motiontest::finish(motiontest::Exit::ExecutionFault); return; }
    auto release = motiontest::onExit([this] { this->endMotion(); });
    if (!motiontest::allowed()) { motiontest::finish(motiontest::Exit::Cancelled); return; }
    if (lockedSide != DriveSide::LEFT && lockedSide != DriveSide::RIGHT) {
        motiontest::finish(motiontest::Exit::ExecutionFault); motiontest::stopOutput(); return;
    }
    const auto selected = motion_config::turn(0); // Original normal angular PID; no selector in swing API.
    PID localPID(selected.p, selected.i, selected.d, selected.windup, true);
    ExitCondition smallExit(selected.smallError, selected.smallMs);
    ExitCondition largeExit(selected.largeError, selected.largeMs);
    Timer timer(timeout);
    const float startTheta = getPose().theta;
    float previousPower = 0;
    bool settling = false;
    std::optional<float> previousRaw, initialDelta;
    distTraveled = 0;
    while (!timer.isDone() && !largeExit.getExit() && !smallExit.getExit() && motionRunning) {
        if (!motiontest::allowed()) break;
        const auto pose = getPose();
        distTraveled = fabs(angleError(pose.theta, startTheta, false));
        const float rawDelta = angleError(theta, pose.theta, false);
        if (previousRaw && sgn(rawDelta) != sgn(*previousRaw)) settling = true;
        previousRaw = rawDelta;
        const float delta = settling ? rawDelta : angleError(theta, pose.theta, false, params.direction);
        if (!initialDelta) initialDelta = delta;
        if (params.minSpeed != 0 && (fabs(delta) < params.earlyExitRange || sgn(delta) != sgn(*initialDelta))) {
            motiontest::finish(motiontest::Exit::EarlyExit); break;
        }
        float power = localPID.update(delta);
        largeExit.update(delta); smallExit.update(delta);
        if (power > params.maxSpeed) power = params.maxSpeed;
        else if (power < -params.maxSpeed) power = -params.maxSpeed;
        if (fabs(delta) > 20) power = slew(power, previousPower, selected.slew);
        if (power < 0 && power > -params.minSpeed) power = -params.minSpeed;
        else if (power > 0 && power < params.minSpeed) power = params.minSpeed;
        previousPower = power;
        const float left = lockedSide == DriveSide::LEFT ? 0 : power;
        const float right = lockedSide == DriveSide::RIGHT ? 0 : -power;
        if (!motiontest::writeOutput(left, right, 0, delta)) break;
        pros::delay(10);
    }
    if (!motiontest::allowed() || !motionRunning)
        motiontest::finish(robot::navigationReady() ? motiontest::Exit::Cancelled : motiontest::Exit::SensorFault);
    else if (timer.isDone()) motiontest::finish(motiontest::Exit::TimedOut);
    else if (smallExit.getExit()) motiontest::finish(motiontest::Exit::SmallSettle);
    else if (largeExit.getExit()) motiontest::finish(motiontest::Exit::LargeSettle);
    motiontest::stopOutput();
    distTraveled = -1;
}
