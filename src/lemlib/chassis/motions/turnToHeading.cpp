#include <cmath>
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/logger/logger.hpp"
#include "lemlib/timer.hpp"
#include "lemlib/util.hpp"
#include "pros/misc.hpp"
#include "robot/telemetry.hpp"
#include "robot/motion_runner.hpp"
#include "main.h"

void lemlib::Chassis::turnToHeading(float theta, int timeout, TurnToHeadingParams params, bool async) {
    params.minSpeed = std::abs(params.minSpeed);
    if (motiontest::directScriptCall()) {
        motiontest::MotionRequest request;
        request.kind = motiontest::Kind::Turn; request.target = {0,0,theta}; request.timeoutMs = timeout;
        request.maxSpeed = params.maxSpeed; request.minSpeed = params.minSpeed;
        request.earlyExitRange = params.earlyExitRange; request.pidSelector = params.pidSelector;
        request.direction = params.direction == AngularDirection::CW_CLOCKWISE ? 1 :
            params.direction == AngularDirection::CCW_COUNTERCLOCKWISE ? 2 : 0;
        motiontest::runScriptMotion(request);
        return;
    }
    if (async || !motiontest::allowed()) { motiontest::finish(motiontest::Exit::Cancelled); return; }
    if (!this->requestMotionStartBounded()) { motiontest::finish(motiontest::Exit::ExecutionFault); return; }
    auto release = motiontest::onExit([this] { this->endMotion(); });
    if (!motiontest::allowed()) { motiontest::finish(motiontest::Exit::Cancelled); return; }
    const auto selected = motion_config::turn(params.pidSelector);
    PID localPID(selected.p, selected.i, selected.d, selected.windup, true);
    ExitCondition smallExit(selected.smallError, selected.smallMs);
    ExitCondition largeExit(selected.largeError, selected.largeMs);
    float targetTheta;
    float deltaTheta;
    float motorPower;
    float prevMotorPower = 0;
    float startTheta = getPose().theta;
    bool settling = false;
    std::optional<float> prevRawDeltaTheta = std::nullopt;
    std::optional<float> prevDeltaTheta = std::nullopt;
    std::uint8_t compState = pros::competition::get_status();
    distTraveled = 0;
    Timer timer(timeout);
    largeExit.reset(); smallExit.reset(); localPID.reset();

    // main loop
    while (!timer.isDone() && !largeExit.getExit() && !smallExit.getExit() && this->motionRunning) {
        if (!motiontest::allowed()) break;
        // update variables
        Pose pose = getPose();

        // update completion vars
        distTraveled = fabs(angleError(pose.theta, startTheta, false));

        targetTheta = theta;

        // check if settling
        const float rawDeltaTheta = angleError(targetTheta, pose.theta, false);
        if (prevRawDeltaTheta == std::nullopt) prevRawDeltaTheta = rawDeltaTheta;
        if (sgn(rawDeltaTheta) != sgn(prevRawDeltaTheta)) settling = true;
        prevRawDeltaTheta = rawDeltaTheta;

        // calculate deltaTheta
        if (settling) deltaTheta = angleError(targetTheta, pose.theta, false);
        else deltaTheta = angleError(targetTheta, pose.theta, false, params.direction);
        if (prevDeltaTheta == std::nullopt) prevDeltaTheta = deltaTheta;

        // motion chaining
        if (params.minSpeed != 0 && (fabs(deltaTheta) < params.earlyExitRange || sgn(deltaTheta) != sgn(prevDeltaTheta))) {
            motiontest::finish(motiontest::Exit::EarlyExit); break;
        }

        // calculate the speed
        motorPower = localPID.update(deltaTheta);
        largeExit.update(deltaTheta); smallExit.update(deltaTheta);

        // cap the speed
        if (motorPower > params.maxSpeed) motorPower = params.maxSpeed;
        else if (motorPower < -params.maxSpeed) motorPower = -params.maxSpeed;
        if (fabs(deltaTheta) > 20) motorPower = slew(motorPower, prevMotorPower, selected.slew);
        if (motorPower < 0 && motorPower > -params.minSpeed) motorPower = -params.minSpeed;
        else if (motorPower > 0 && motorPower < params.minSpeed) motorPower = params.minSpeed;
        prevMotorPower = motorPower;

        // move the drivetrain
        if (!motiontest::writeOutput(motorPower, -motorPower, 0, deltaTheta)) break;

        pros::delay(10);
    }

    // stop the drivetrain
    if (!motiontest::allowed() || !this->motionRunning)
        motiontest::finish(robot::navigationReady() ? motiontest::Exit::Cancelled : motiontest::Exit::SensorFault);
    else if (timer.isDone()) motiontest::finish(motiontest::Exit::TimedOut);
    else if (smallExit.getExit()) motiontest::finish(motiontest::Exit::SmallSettle);
    else if (largeExit.getExit()) motiontest::finish(motiontest::Exit::LargeSettle);
    motiontest::stopOutput();
    // set distTraveled to -1 to indicate that the function has finished
    distTraveled = -1;
}
