#include <cmath>
#include "lemlib/timer.hpp"
#include "main.h"
#include "math.h"
#include "robot/telemetry.hpp"
#include "robot/motion_runner.hpp"
using namespace std;

void lemlib::Chassis::driveStraight(float inches, int timeout, MoveToPointParams params, bool async) {
    // Compass heading: zero along +Y, clockwise positive. Capture once; never
    // recalculate the destination from a moving pose in the control loop.
    const Pose start = getPose(true);
    params.forwards = inches >= 0;
    params.chasePoint = false;
    params.lockedHeading = radToDeg(start.theta);
    moveToPoint(start.x + inches * std::sin(start.theta),
                start.y + inches * std::cos(start.theta), timeout, params, async);
}

void lemlib::Chassis::moveToPoint(float x, float y, int timeout, MoveToPointParams params, bool async) {
    params.earlyExitRange = fabs(params.earlyExitRange);
    if (motiontest::directScriptCall()) {
        motiontest::MotionRequest request;
        request.kind = motiontest::Kind::Point; request.target = {x,y,params.lockedHeading.value_or(0)}; request.timeoutMs = timeout;
        request.holdHeading = params.lockedHeading.has_value();
        request.forwards = params.forwards; request.maxSpeed = params.maxSpeed; request.minSpeed = params.minSpeed;
        request.earlyExitRange = params.earlyExitRange; request.pidSelector = params.pidSelector;
        request.clampDistance = params.clampDistance; request.chasePoint = params.chasePoint;
        motiontest::runScriptMotion(request);
        return; // synchronous inside the persistent script, even with the default async argument
    }
    // The persistent test worker owns argument copies and the lock lifetime.
    // Direct/unmanaged async calls are deliberately unavailable in this milestone.
    if (async || !motiontest::allowed()) { motiontest::finish(motiontest::Exit::Cancelled); return; }
    if (!this->requestMotionStartBounded()) { motiontest::finish(motiontest::Exit::ExecutionFault); return; }
    auto release = motiontest::onExit([this] { this->endMotion(); });
    if (!motiontest::allowed()) { motiontest::finish(motiontest::Exit::Cancelled); return; }

    // select PID settings based on pidSelector
    ControllerSettings selectedLateralSettings = (params.pidSelector == 0) ? lateralSettings : lateralSettingsCurve;
    ControllerSettings selectedHeadingSettings = (params.pidSelector == 0) ? headingSettings : headingSettingsCurve;
    if (params.pidSelector == 2) { // headingCurveExtreme: steering gains only, same exits as the curve preset
        const auto extreme = motion_config::headingCurveExtreme;
        selectedHeadingSettings.kP = extreme.p; selectedHeadingSettings.kI = extreme.i;
        selectedHeadingSettings.kD = extreme.d; selectedHeadingSettings.windupRange = extreme.windup;
    }

    // create local PIDs and exit conditions
    PID localLateralPID(selectedLateralSettings.kP, selectedLateralSettings.kI, selectedLateralSettings.kD, selectedLateralSettings.windupRange, true);
    // localHeadingPID uses selectedHeadingSettings
    PID localHeadingPID(selectedHeadingSettings.kP, selectedHeadingSettings.kI, selectedHeadingSettings.kD, selectedHeadingSettings.windupRange, true);
    ExitCondition localLateralLargeExit(selectedLateralSettings.largeError, selectedLateralSettings.largeErrorTimeout);
    ExitCondition localLateralSmallExit(selectedLateralSettings.smallError, selectedLateralSettings.smallErrorTimeout);

    // reset local PIDs and exit conditions
    localLateralPID.reset();
    localLateralLargeExit.reset();
    localLateralSmallExit.reset();
    localHeadingPID.reset();

    // initialize vars used between iterations
    Pose lastPose = getPose(true, true);
    distTraveled = 0;
    Timer timer(timeout);
    bool close = false;
    float prevLateralOut = 0; // previous lateral power
    float prevHeadingOut = 0; // previous heading power
    const int compState = pros::competition::get_status();
    std::optional<bool> prevSide = std::nullopt;

    // calculate target pose in standard form
    Pose target(x, y);
    // A point coincident with the starting pose has no bearing. Keep the
    // current travel orientation instead of treating atan2(0, 0) as a target.
    constexpr float bearingEpsilonIn = 0.0001f;
    constexpr float headingHoldDistanceIn = 6.5f;
    const float pathAngle = !params.chasePoint && params.lockedHeading
        ? float(M_PI_2) - degToRad(*params.lockedHeading) + (params.forwards ? 0 : float(M_PI))
        : lastPose.distance(target) > bearingEpsilonIn ? lastPose.angle(target)
        : (params.forwards ? lastPose.theta : lastPose.theta + float(M_PI));
    float approachHeading = pathAngle;
    bool approachHeadingLocked = false;

    // main loop
    while (!timer.isDone() && ((!localLateralSmallExit.getExit() && !localLateralLargeExit.getExit()) || !close) &&
           this->motionRunning) {
        if (!motiontest::allowed()) break;
        // update position
        const Pose pose = getPose(true, true);
        
        // update distance traveled
        distTraveled += params.chasePoint ? pose.distance(lastPose) :
            std::fabs((pose.x - lastPose.x) * std::cos(pathAngle) +
                      (pose.y - lastPose.y) * std::sin(pathAngle));
        lastPose = pose;

        // calculate distance to the target point
        const float distTarget = pose.distance(target);
        // Fixed-line mode measures signed remaining travel along the ORIGINAL
        // line. Sideways slip cannot turn its heading target or inflate distance.
        const float alongRemaining = (target.x - pose.x) * std::cos(pathAngle) +
                                     (target.y - pose.y) * std::sin(pathAngle);
        const float controlDistance = params.chasePoint ? distTarget : std::fabs(alongRemaining);
        motiontest::reportRemaining(controlDistance); // one-shot mid-motion action (whenWithin)

        // check if the robot is close enough to the target to start settling
        if ((params.chasePoint ? distTarget < 7.5 : alongRemaining < 7.5) && close == false) {
            close = true;
        }

        // motion chaining
        const bool side = params.chasePoint ?
            (pose.y - target.y) * -sin(pose.angle(target)) <= (pose.x - target.x) * cos(pose.angle(target)) + params.earlyExitRange :
            alongRemaining > params.earlyExitRange;
        if (prevSide == std::nullopt) prevSide = side;
        const bool sameSide = side == prevSide;
        // exit if close
        if ((!sameSide || (!params.chasePoint && !side)) && params.minSpeed != 0) {
            motiontest::finish(motiontest::Exit::EarlyExit); break;
        }
        prevSide = side;

        // calculate error
        const float adjustedRobotTheta = params.forwards ? pose.theta : pose.theta + M_PI;
        const float targetBearing = pose.angle(target);
        
        // Decide if we chase the "Carrot" or stay on the "Rail"
        float targetHeading;
        float lateralError;
        if (params.chasePoint) {
            if (!approachHeadingLocked) {
                // Keep the last meaningful bearing if a sample lands exactly
                // on the target. Latch the DESIRED travel heading, not the
                // robot's actual heading, so existing misalignment is corrected.
                if (distTarget > bearingEpsilonIn) approachHeading = targetBearing;
                if (distTarget < headingHoldDistanceIn) approachHeadingLocked = true;
            }
            // Keep steering active near the point without chasing an unstable
            // bearing. Once latched, do not unlock on overshoot/radius recrossing.
            targetHeading = approachHeading;
            // Translation still uses the live point: its sign must reverse if
            // we pass the target, independently of the held steering heading.
            lateralError = distTarget * cos(angleError(pose.theta, targetBearing));
        } else {
            targetHeading = pathAngle;
            // Reverse the distance error after crossing the endpoint, while
            // keeping the nose heading unchanged for both travel directions.
            lateralError = params.forwards ? alongRemaining : -alongRemaining;
        }

        // Correct toward the live bearing, held approach heading, or fixed line.
        const float headingError = angleError(adjustedRobotTheta, targetHeading);

        // update exit conditions
        localLateralSmallExit.update(lateralError);
        localLateralLargeExit.update(lateralError);

        // get output from PIDs
        float lateralOut = localLateralPID.update(lateralError);
        float headingOut = localHeadingPID.update(radToDeg(headingError));
        
        // apply drive clamping only if we are stopping or have passed the early exit point
        if (params.clampDistance) {
            if (controlDistance < (distTraveled / 3.0)) {
                float clampLimit = controlDistance * 4.0;
                lateralOut = std::clamp(lateralOut, -clampLimit, clampLimit);

                // provide minimum voltage to ensure the robot reaches the target
                if (params.forwards && lateralOut < 6 && lateralOut > 0) lateralOut = 6;
                if (!params.forwards && lateralOut > -6 && lateralOut < 0) lateralOut = -6;
            }
        }

        // apply restrictions on heading speed
        headingOut = std::clamp(headingOut, -params.maxSpeed, params.maxSpeed);

        // apply restrictions on lateral speed
        lateralOut = std::clamp(lateralOut, -params.maxSpeed, params.maxSpeed);
        // constrain lateral output by max accel
        // but not for decelerating, since that would interfere with settling
        if (!close) lateralOut = slew(lateralOut, prevLateralOut, selectedLateralSettings.slew);

        // prevent moving in the wrong direction
        if (params.forwards && !close) lateralOut = std::fmax(lateralOut, 0);
        else if (!params.forwards && !close) lateralOut = std::fmin(lateralOut, 0);

        // constrain lateral output by the minimum speed
        if (params.forwards && lateralOut < fabs(params.minSpeed) && lateralOut > 0) lateralOut = fabs(params.minSpeed);
        if (!params.forwards && -lateralOut < fabs(params.minSpeed) && lateralOut < 0)
            lateralOut = -fabs(params.minSpeed);

        // update previous output
        prevHeadingOut = headingOut;
        prevLateralOut = lateralOut;

        // ratio the speeds to respect the max speed and prioritize heading
        float leftPower = lateralOut + headingOut;
        float rightPower = lateralOut - headingOut;
        const float maxMag = std::max(std::fabs(leftPower), std::fabs(rightPower));
        if (maxMag > params.maxSpeed) {
            float excess = maxMag - params.maxSpeed;
            lateralOut -= (lateralOut > 0) ? excess : -excess;
            leftPower = lateralOut + headingOut;
            rightPower = lateralOut - headingOut;
        }

        // move the drivetrain
        if (!motiontest::writeOutput(leftPower, rightPower, lateralError, radToDeg(headingError))) break;

        // delay to save resources
        pros::delay(10);
    }

    // stop the drivetrain
    if (!motiontest::allowed() || !this->motionRunning) {
        motiontest::finish(robot::navigationReady() ? motiontest::Exit::Cancelled : motiontest::Exit::SensorFault);
    } else if (timer.isDone()) motiontest::finish(motiontest::Exit::TimedOut);
    else if (localLateralSmallExit.getExit()) motiontest::finish(motiontest::Exit::SmallSettle);
    else if (localLateralLargeExit.getExit()) motiontest::finish(motiontest::Exit::LargeSettle);
    motiontest::finishMotionOutput();
    motiontest::clearHook(); // an un-fired whenWithin never leaks into the next motion
    // set distTraveled to -1 to indicate that the function has finished
    distTraveled = -1;
}
