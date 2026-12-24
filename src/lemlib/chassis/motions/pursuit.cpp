// Adapted from LemLib's MIT-licensed pursuit implementation. Original credit:
// The implementation below is mostly based off of the document written by Dawgma:
// https://www.chiefdelphi.com/uploads/default/original/3X/b/e/be0e06de00e07db66f97686505c3f4dde2e332dc.pdf
// Geometry remains pure pursuit; motor ownership belongs to motiontest, never this file.
#include <cstdio>
#include "main.h"
#include "lemlib/timer.hpp"
#include "lemlib/util.hpp"
#include "robot/motion_runner.hpp"

void lemlib::Chassis::follow(const asset& assetPath, float lookahead, int timeout, bool forwards, bool async) {
    (void)async; // Route scheduling uses motiontest::asyncMotions(); the worker owns execution.
    follow(assetPath,lookahead,timeout,pursuit::FollowOptions{.forwards=forwards});
}

void lemlib::Chassis::follow(const asset& assetPath, float lookahead, int timeout, pursuit::FollowOptions options) {
    if (!motiontest::directScriptCall()) return; // Startup/driver/unmanaged calls cannot start a path.
    // An incoming explicit handoff remains bounded by the output owner's 50 ms
    // deadline, including while these bounded path bytes are parsed. Otherwise
    // the preceding motion has already stopped. Invalid data stops immediately.
    motiontest::clearHook(); // Point-only whenWithin requests must not leak past this path.
    motiontest::MotionRequest request;
    request.kind=motiontest::Kind::Path; request.timeoutMs=timeout;
    request.forwards=options.forwards; request.lookaheadIn=lookahead;
    request.maxSpeed=options.maxSpeed; request.minSpeed=options.minSpeed;
    request.earlyExitRange=std::fabs(options.earlyExitRange);
    if (motiontest::allowed()) {
        auto parsed=pursuit::parse(reinterpret_cast<const char*>(assetPath.buf),assetPath.size);
        if (parsed.path && options.reverseOrder) parsed=pursuit::reversed(*parsed.path,options.reverseDeceleration);
        request.path=parsed.path;
        if (parsed.error) std::printf("PATH rejected: %s\n",parsed.error);
        if (request.path) {
            const auto end=request.path->endpoint(); request.target={end.x,end.y,0};
        }
    }
    if (!request.path) motiontest::stopOutput();
    motiontest::runScriptMotion(request); // Malformed data produces a FAULT row, not partial motion.
}

void lemlib::Chassis::follow(const pursuit::Path& path, float lookahead, int timeout, bool forwards, bool async) {
    follow(path,lookahead,timeout,pursuit::FollowOptions{.forwards=forwards},async);
}

void lemlib::Chassis::follow(const pursuit::Path& path, float lookahead, int timeout, pursuit::FollowOptions options, bool async) {
    // Retain output only on an explicitly chained, successful terminal exit.
    // Faults, cancellation, timeout and unchained paths still stop on every exit.
    auto stop=motiontest::onExit([this] {
        motiontest::finishMotionOutput(); motiontest::clearHook(); distTraveled=-1;
    });
    if (async || !motiontest::allowed()) { motiontest::finish(motiontest::Exit::Cancelled); return; }
    if (!path.valid() || !std::isfinite(lookahead) || lookahead<=0 || timeout<=0 ||
        timeout>motion_config::maxRunMs || !std::isfinite(drivetrain.trackWidth) || drivetrain.trackWidth<=0 ||
        !std::isfinite(options.maxSpeed) || options.maxSpeed<=0 || options.maxSpeed>127 ||
        !std::isfinite(options.minSpeed) || options.minSpeed<0 || options.minSpeed>options.maxSpeed ||
        !std::isfinite(options.earlyExitRange)) {
        motiontest::finish(motiontest::Exit::ExecutionFault); return;
    }
    if (!requestMotionStartBounded()) { motiontest::finish(motiontest::Exit::ExecutionFault); return; }
    auto release=motiontest::onExit([this] { endMotion(); });
    Timer timer(timeout);
    const float exitRange=options.minSpeed>0 ? std::fabs(options.earlyExitRange) : 0;
    const auto earlySample=exitRange>0 ? pursuit::firstSampleInTail(path,exitRange) : path.stopIndex;
    std::size_t closestIndex=0,lookaheadSegment=0;
    float previousSpeed=0;
    bool wroteOutput=false;
    auto last=getPose(true);
    distTraveled=0;
    while (true) {
        if (!motiontest::allowed() || !motionRunning) {
            motiontest::finish(robot::navigationReady() ? motiontest::Exit::Cancelled : motiontest::Exit::SensorFault);
            return;
        }
        if (timer.isDone()) { motiontest::finish(motiontest::Exit::TimedOut); return; }
        const auto pose=getPose(true);
        if (!std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.theta)) {
            motiontest::finish(motiontest::Exit::ExecutionFault); return;
        }
        distTraveled+=std::hypot(pose.x-last.x,pose.y-last.y); last=pose;
        const pursuit::Point position{pose.x,pose.y,0};
        closestIndex=pursuit::closest(path,position,closestIndex);
        // Terminal-zero always stops. An optional early exit also checks path
        // progress, so merely passing near the endpoint earlier isn't enough.
        if (closestIndex==path.stopIndex || (closestIndex>=earlySample &&
            pursuit::distance(position,path.endpoint())<=exitRange)) {
            if (!wroteOutput) motiontest::stopOutput(); // Never forward an incoming command without running this path.
            motiontest::finish(motiontest::Exit::EarlyExit); return;
        }
        const auto aim=pursuit::lookahead(path,position,closestIndex,lookaheadSegment,lookahead);
        const float travelHeading=pose.theta+(options.forwards ? 0 : float(M_PI));
        const float curve=pursuit::curvature(position,travelHeading,aim);
        const float targetSpeed=std::clamp(path.points[closestIndex].speed,options.minSpeed,options.maxSpeed);
        const float speed=slew(targetSpeed,previousSpeed,lateralSettings.slew);
        previousSpeed=speed;
        const auto commands=pursuit::wheelCommands(speed,curve,drivetrain.trackWidth,options.forwards,options.maxSpeed);
        const float endpointError=pursuit::distance(position,path.endpoint());
        const float bearing=std::atan2(aim.x-pose.x,aim.y-pose.y);
        const float headingError=motiontest::wrappedError(radToDeg(bearing),radToDeg(travelHeading));
        if (!motiontest::writeOutput(commands.left,commands.right,endpointError,headingError)) return;
        wroteOutput=true;
        pros::delay(10);
    }
}
