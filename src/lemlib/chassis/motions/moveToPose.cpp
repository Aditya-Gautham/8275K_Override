#include <cmath>
#include <optional>
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/timer.hpp"
#include "lemlib/util.hpp"
#include "robot/motion_runner.hpp"
#include "main.h"

// LemLib's boomerang/carrot approach, adapted to the same owned synchronous
// worker as Point/Turn. Keep the upstream LemLib license in include/lemlib/LICENSE.
void lemlib::Chassis::moveToPose(float x, float y, float theta, int timeout, MoveToPoseParams params, bool async) {
    if (async || !motiontest::allowed()) { motiontest::finish(motiontest::Exit::Cancelled); return; }
    if (!requestMotionStartBounded()) { motiontest::finish(motiontest::Exit::ExecutionFault); return; }
    auto release = motiontest::onExit([this] {
        motiontest::stopOutput();
        motiontest::clearHook(); distTraveled = -1;
        endMotion();
    });
    if (!motiontest::allowed()) { motiontest::finish(motiontest::Exit::Cancelled); return; }

    motiontest::MotionRequest validation;
    validation.kind = motiontest::Kind::Pose; validation.target = {x, y, theta};
    validation.timeoutMs = timeout; validation.pidSelector = params.pidSelector;
    validation.maxSpeed = params.maxSpeed; validation.minSpeed = params.minSpeed;
    validation.earlyExitRange = params.earlyExitRange; validation.lead = params.lead;
    validation.horizontalDrift = params.horizontalDrift;
    if (!motiontest::validRequest(validation)) { motiontest::finish(motiontest::Exit::ExecutionFault); return; }
    if (params.horizontalDrift == 0) params.horizontalDrift = drivetrain.horizontalDrift;
    if (!std::isfinite(params.horizontalDrift) || params.horizontalDrift <= 0) {
        motiontest::finish(motiontest::Exit::ExecutionFault); return;
    }
    const auto lateral = params.pidSelector == 0 ? lateralSettings : lateralSettingsCurve;
    const auto heading = params.pidSelector == 0 ? headingSettings : headingSettingsCurve;
    PID positionPID(lateral.kP, lateral.kI, lateral.kD, lateral.windupRange, true);
    PID steeringPID(heading.kP, heading.kI, heading.kD, heading.windupRange, true);
    ExitCondition positionSmall(lateral.smallError, lateral.smallErrorTimeout);
    ExitCondition positionLarge(lateral.largeError, lateral.largeErrorTimeout);
    ExitCondition headingSmall(heading.smallError, heading.smallErrorTimeout);
    ExitCondition headingLarge(heading.largeError, heading.largeErrorTimeout);
    positionPID.reset(); steeringPID.reset();
    positionSmall.reset(); positionLarge.reset(); headingSmall.reset(); headingLarge.reset();

    // theta always means physical NOSE heading, including reverse requests.
    Pose target(x, y, M_PI_2 - degToRad(theta));
    if (!params.forwards) target.theta = std::fmod(target.theta + M_PI, 2 * M_PI);
    Pose lastPose = getPose(true, true);
    Timer timer(timeout);
    distTraveled = 0;
    bool close = false;
    std::optional<bool> previousSide;
    float previousLateral = 0;
    auto currentWindow = [](ExitCondition& condition, float error, float band) {
        // Shared ExitCondition latches success. Reset this local window if it
        // leaves its band so position and heading must be satisfied together.
        if (std::fabs(error) > band) condition.reset();
        else condition.update(error);
        return condition.getExit();
    };

    while (!timer.isDone() && motionRunning) {
        if (!motiontest::allowed()) break;
        const Pose pose = getPose(true, true);
        if (!std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.theta) ||
            !std::isfinite(lastPose.x) || !std::isfinite(lastPose.y)) {
            motiontest::finish(motiontest::Exit::ExecutionFault); return;
        }
        distTraveled += pose.distance(lastPose);
        lastPose = pose;
        const float distance = pose.distance(target);
        motiontest::reportRemaining(distance); // one-shot mid-motion action (whenWithin)
        if (distance < 7.5f) close = true;

        // Reverse travel flips the movement frame, not the public nose target.
        const float adjustedHeading = params.forwards ? pose.theta : pose.theta + M_PI;
        const float finalHeadingError = radToDeg(angleError(adjustedHeading, target.theta));
        if (!std::isfinite(distance) || !std::isfinite(finalHeadingError)) {
            motiontest::finish(motiontest::Exit::ExecutionFault); return;
        }
        const bool ps = currentWindow(positionSmall, distance, lateral.smallError);
        const bool pl = currentWindow(positionLarge, distance, lateral.largeError);
        const bool hs = currentWindow(headingSmall, finalHeadingError, heading.smallError);
        const bool hl = currentWindow(headingLarge, finalHeadingError, heading.largeError);
        if (close && (ps || pl) && (hs || hl)) {
            motiontest::finish(ps && hs ? motiontest::Exit::SmallSettle : motiontest::Exit::LargeSettle);
            return;
        }

        // calculate the carrot point; settle to the requested nose heading near target
        Pose carrot = target - Pose(std::cos(target.theta), std::sin(target.theta)) * params.lead * distance;
        if (close) carrot = target;
        const bool robotSide = (pose.y - target.y) * -std::sin(target.theta) <=
            (pose.x - target.x) * std::cos(target.theta) + params.earlyExitRange;
        const bool carrotSide = (carrot.y - target.y) * -std::sin(target.theta) <=
            (carrot.x - target.x) * std::cos(target.theta) + params.earlyExitRange;
        const bool sameSide = robotSide == carrotSide;
        if (close && params.minSpeed != 0 && previousSide && *previousSide && !sameSide) {
            motiontest::finish(motiontest::Exit::EarlyExit); return;
        }
        previousSide = sameSide;

        const float headingError = close ? degToRad(finalHeadingError) : angleError(adjustedHeading, pose.angle(carrot));
        float lateralError = pose.distance(carrot);
        if (close) lateralError *= std::cos(angleError(pose.theta, pose.angle(carrot)));
        else lateralError *= sgn(std::cos(angleError(pose.theta, pose.angle(carrot))));
        float lateralOut = positionPID.update(lateralError);
        float headingOut = steeringPID.update(radToDeg(headingError));
        if (!std::isfinite(lateralOut) || !std::isfinite(headingOut)) {
            motiontest::finish(motiontest::Exit::ExecutionFault); return;
        }
        headingOut = std::clamp(headingOut, -params.maxSpeed, params.maxSpeed);
        lateralOut = std::clamp(lateralOut, -params.maxSpeed, params.maxSpeed);
        if (!close) lateralOut = slew(lateralOut, previousLateral, lateral.slew);

        // Equivalent to LemLib's curvature calculation without tan(theta)'s
        // cardinal-heading singularities or 0/0 when carrot == pose.
        const float dx = carrot.x - pose.x, dy = carrot.y - pose.y;
        const float distanceSquared = dx * dx + dy * dy;
        const float curvature = distanceSquared > 1e-8f ?
            2 * (std::sin(pose.theta) * dx - std::cos(pose.theta) * dy) / distanceSquared : 0;
        if (!std::isfinite(curvature)) { motiontest::finish(motiontest::Exit::ExecutionFault); return; }
        if (std::fabs(curvature) > 1e-8f) {
            const float maxSlipSpeed = std::sqrt(params.horizontalDrift / std::fabs(curvature) * 9.8f);
            if (!std::isfinite(maxSlipSpeed)) { motiontest::finish(motiontest::Exit::ExecutionFault); return; }
            lateralOut = std::clamp(lateralOut, -maxSlipSpeed, maxSlipSpeed);
        }
        // prioritize heading movement over lateral movement
        const float overturn = std::fabs(headingOut) + std::fabs(lateralOut) - params.maxSpeed;
        if (overturn > 0) lateralOut -= lateralOut > 0 ? overturn : -overturn;
        if (!close) lateralOut = params.forwards ? std::fmax(lateralOut, 0) : std::fmin(lateralOut, 0);
        if (params.forwards && lateralOut > 0 && lateralOut < params.minSpeed) lateralOut = params.minSpeed;
        if (!params.forwards && lateralOut < 0 && -lateralOut < params.minSpeed) lateralOut = -params.minSpeed;
        previousLateral = lateralOut;
        float leftPower = lateralOut + headingOut, rightPower = lateralOut - headingOut;
        const float ratio = std::max(std::fabs(leftPower), std::fabs(rightPower)) / params.maxSpeed;
        if (ratio > 1) { leftPower /= ratio; rightPower /= ratio; }
        if (!motiontest::writeOutput(leftPower, rightPower, distance, finalHeadingError)) break;
        pros::delay(10);
    }
    if (!motiontest::allowed() || !motionRunning) {
        motiontest::finish(robot::navigationReady() ? motiontest::Exit::Cancelled : motiontest::Exit::SensorFault);
    } else if (timer.isDone()) motiontest::finish(motiontest::Exit::TimedOut);
    motiontest::clearHook(); // an un-fired whenWithin never leaks into the next motion
}
