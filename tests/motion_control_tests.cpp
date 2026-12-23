// Executes the REAL instrumented Point/Turn/Pose, PID, timer and exit
// sources against a fake clock/pose/output adapter. Not a physical robot model.
#include <algorithm>
#include <cmath>
#include <cassert>
#include <cstdio>
#include <limits>
#include <thread>
#include <mutex>
#include <functional>
#include <string>
#include <vector>
#include "main.h"
#include "robot/motion_runner.hpp"
#include "robot/motion_protocol.hpp"
#include "robot/auton_geometry.hpp"
#include "robot/motion_chaining.hpp"
namespace fixture {
unsigned hookFired=0;
unsigned now=0, cancelAt=0, faultAt=0, writes=0;
bool enabled=true,healthy=true,acquisitionFailure=false,cancelAfterAcquire=false,stopAckFailure=false;
bool directCall=false;
unsigned intercepted=0;
motiontest::MotionRequest captured;
motiontest::ChainHandoff handoff;
lemlib::Pose position{0,0,0}; float left=0,right=0;
float firstLeft=0,firstRight=0,peakCommand=0,peakLinear=0;
struct Output { float left, right, error, heading; };
std::vector<Output> outputs;
std::function<void(unsigned)> poseAt;
std::function<void()> onAcquire;
motiontest::Exit outcome=motiontest::Exit::Running;
void tick(unsigned ms) {
    now+=ms; if(cancelAt && now>=cancelAt) enabled=false; if(faultAt && now>=faultAt) healthy=false;
    if(poseAt) poseAt(now);
    if(!enabled || !healthy || handoff.expired(now)) { left=right=0; handoff.clear(); }
}
void reset() { now=cancelAt=faultAt=writes=0;enabled=healthy=true; acquisitionFailure=cancelAfterAcquire=false;
    directCall=false;intercepted=0;captured={};handoff.clear();outputs.clear();
    stopAckFailure=false;left=right=firstLeft=firstRight=peakCommand=peakLinear=0;poseAt={};onAcquire={};position={0,0,0};outcome=motiontest::Exit::Running; }
}
namespace motiontest {
bool directScriptCall() { return fixture::directCall; }
void runScriptMotion(MotionRequest request) { fixture::captured=request; ++fixture::intercepted; }
bool allowed() { return fixture::enabled && fixture::healthy; }
void finish(Exit exit) { fixture::outcome=prioritizeExit(fixture::outcome,exit); }
bool writeOutput(float left,float right,float error,float heading) {
    if(!std::isfinite(left)||!std::isfinite(right)||!std::isfinite(error)||!std::isfinite(heading)) {finish(Exit::ExecutionFault);return false;}
    assert(allowed()); fixture::handoff.clear(); fixture::left=left; fixture::right=right;
    if(!fixture::writes) {fixture::firstLeft=left;fixture::firstRight=right;}
    fixture::peakCommand=std::max(fixture::peakCommand,std::max(std::fabs(left),std::fabs(right)));
    fixture::peakLinear=std::max(fixture::peakLinear,std::fabs((left+right)/2));
    fixture::outputs.push_back({left,right,error,heading});
    ++fixture::writes; return true;
}
void stopOutput() { fixture::left=fixture::right=0; fixture::handoff.clear(); if(fixture::stopAckFailure) finish(Exit::ExecutionFault); }
void finishMotionOutput() {
    if (allowed() && chainingExit(fixture::captured, fixture::outcome)) fixture::handoff.retain(fixture::now);
    else stopOutput();
}
}
void testPointApproachHeadingHold(lemlib::Chassis& c) {
    using motiontest::Exit;
    constexpr float epsilon=0.002f;
    // Even a move starting inside the near-target zone corrects its desired
    // bearing, not the current misaligned nose. Reverse keeps nose/travel distinct.
    for (bool forwards : {true,false}) {
        for (bool chase : {true,false}) {
            fixture::reset(); fixture::position.theta=forwards ? 20 : 200;
            lemlib::MoveToPointParams p; p.forwards=forwards; p.chasePoint=chase; p.maxSpeed=50;
            c.moveToPoint(0,5,20,p,false);
            assert(fixture::outcome==Exit::TimedOut && fixture::outputs.size()==2);
            const auto& first=fixture::outputs.front();
            assert(std::fabs(first.heading+20)<epsilon && first.left<first.right);
            assert(forwards ? first.error>0 : first.error<0);
            assert(fixture::peakCommand<=50.001f && fixture::left==0 && fixture::right==0 && !c.locked);
        }
        // First entry latches +Y travel. Sideways displacement, leaving the
        // radius, and overshooting must not change that steering target.
        fixture::reset(); fixture::position.theta=forwards ? 0 : 180;
        fixture::poseAt=[forwards](unsigned t) {
            const float nose=forwards ? 10 : 190;
            if(t==10) fixture::position={0,6,nose};
            if(t==20) fixture::position={3,8,nose};
            if(t==30) fixture::position={6,4,nose}; // Outside the latch radius again.
            if(t>=40) fixture::position={0,13,nose}; // Past target: drive error reverses.
        };
        lemlib::MoveToPointParams p; p.forwards=forwards;
        c.moveToPoint(0,12,50,p,false);
        assert(fixture::outputs.size()==5 && fixture::outcome==Exit::TimedOut);
        for(unsigned i=1;i<fixture::outputs.size();++i)
            assert(std::fabs(fixture::outputs[i].heading+10)<epsilon);
        assert(forwards ? fixture::outputs.back().error<0 : fixture::outputs.back().error>0);

        // A sample may jump directly onto the target. Its undefined geometric
        // bearing must not replace the last valid approach bearing.
        fixture::reset(); fixture::position.theta=forwards ? 0 : 180;
        fixture::poseAt=[forwards](unsigned) {fixture::position={0,12,forwards ? 10.f : 190.f};};
        c.moveToPoint(0,12,20,p,false);
        assert(fixture::outputs.size()==2);
        assert(std::fabs(fixture::outputs.back().heading+10)<epsilon);
        assert(std::fabs(fixture::outputs.back().error)<epsilon);

        // Heading wraparound uses the one-degree correction, not a full turn.
        fixture::reset(); fixture::position.theta=forwards ? 359 : 179;
        c.moveToPoint(0,5,20,p,false);
        assert(std::fabs(fixture::outputs.front().heading-1)<epsilon);

        // Already at the target: neither pursuit nor fixed-line mode may
        // invent a bearing from atan2(0,0) and turn the robot.
        for (bool chase : {true,false}) {
            fixture::reset(); fixture::position={3,4,37}; p.chasePoint=chase;
            c.moveToPoint(3,4,1000,p,false);
            assert(fixture::outcome==Exit::SmallSettle && !c.locked);
            for(const auto& output:fixture::outputs) {
                assert(std::fabs(output.heading)<epsilon && std::fabs(output.error)<epsilon);
                assert(std::fabs(output.left)<epsilon && std::fabs(output.right)<epsilon);
            }
        }
    }
    // Outside the radius it is still point seeking; only the first near-target
    // sample changes to heading hold, without locking the entire move at start.
    fixture::reset();
    fixture::poseAt=[](unsigned t) {
        if(t==10) fixture::position={3,4,0};
        if(t==20) fixture::position={0,6,0};
        if(t>=30) fixture::position={2,8,0};
    };
    c.moveToPoint(0,12,40,{},false);
    assert(fixture::outputs.size()==4 && fixture::outputs[1].heading < -20);
    assert(std::fabs(fixture::outputs[2].heading)<epsilon && std::fabs(fixture::outputs[3].heading)<epsilon);
    // The latch belongs to one request, never to the chassis or next move.
    fixture::reset(); c.moveToPoint(0,5,20,{},false);
    assert(std::fabs(fixture::outputs.front().heading)<epsilon);
    fixture::reset(); c.moveToPoint(5,0,20,{},false);
    assert(std::fabs(fixture::outputs.front().heading-90)<epsilon);

    // Heading feedback must not bypass existing cancellation/sensor-fault stops.
    for (bool fault : {false,true}) {
        fixture::reset(); fixture::position.theta=10;
        if(fault) fixture::faultAt=20; else fixture::cancelAt=20;
        c.moveToPoint(0,5,1000,{},false);
        assert(fixture::firstLeft!=fixture::firstRight);
        assert(fixture::outcome==(fault ? Exit::SensorFault : Exit::Cancelled));
        assert(fixture::left==0 && fixture::right==0 && !c.locked);
    }
}
void testChainedPointAndTurn(lemlib::Chassis& c) {
    using motiontest::Exit;
    // Actual Point controller early exit retains its last nonzero command.
    fixture::reset(); fixture::captured.chainToNext=true; fixture::captured.minSpeed=20;
    fixture::poseAt=[](unsigned t){ fixture::position.y=t>=20 ? 8.5f : 3.f; };
    c.moveToPoint(0,10,1000,{.minSpeed=20,.earlyExitRange=2},false);
    assert(fixture::outcome==Exit::EarlyExit && !c.locked && fixture::left!=0);
    const unsigned exited=fixture::now;
    motiontest::finishMotionOutput(); // Runner's second finish must not extend the deadline.
    fixture::tick(49); assert(fixture::left!=0);
    fixture::tick(1); assert(fixture::now==exited+50 && fixture::left==0 && fixture::right==0);
    // Actual Turn controller -> next Point controller, no intermediate zero.
    fixture::reset(); fixture::captured.chainToNext=true; fixture::captured.minSpeed=20;
    fixture::captured.kind=motiontest::Kind::Turn;
    fixture::poseAt=[](unsigned t){ if(t>=10) fixture::position.theta=89; };
    c.turnToHeading(90,1000,{.minSpeed=20,.earlyExitRange=3},false);
    assert(fixture::outcome==Exit::EarlyExit && fixture::left!=0 && !c.locked);
    fixture::captured={}; fixture::outcome=Exit::Running; fixture::poseAt={};
    c.moveToPoint(10,0,20,{},false);
    assert(fixture::outcome==Exit::TimedOut && fixture::left==0 && fixture::right==0 && !c.locked);
    // Disable/sensor loss also stop during the gap, without another motion call.
    for(bool sensorFault : {false,true}) {
        fixture::reset(); fixture::captured.chainToNext=true; fixture::captured.minSpeed=20;
        fixture::captured.kind=motiontest::Kind::Turn;
        fixture::poseAt=[](unsigned t){ if(t>=10) fixture::position.theta=89; };
        c.turnToHeading(90,1000,{.minSpeed=20,.earlyExitRange=3},false);
        assert(fixture::left!=0);
        if(sensorFault) fixture::faultAt=fixture::now+10;
        else fixture::cancelAt=fixture::now+10;
        fixture::tick(10); assert(fixture::left==0 && fixture::right==0);
    }
    // Opt-in never retains a timeout, cancellation or sensor-fault command.
    for(int fault=0;fault<3;++fault) {
        fixture::reset(); fixture::captured.chainToNext=true; fixture::captured.minSpeed=20;
        fixture::cancelAt=fault==1 ? 10 : 0; fixture::faultAt=fault==2 ? 10 : 0;
        c.moveToPoint(0,24,20,{.minSpeed=20,.earlyExitRange=1},false);
        assert(fixture::outcome==(fault==0 ? Exit::TimedOut : fault==1 ? Exit::Cancelled : Exit::SensorFault));
        assert(fixture::left==0 && fixture::right==0 && !c.locked);
    }
}
void testDriveStraight(lemlib::Chassis& c) {
    using motiontest::Exit;
    constexpr float epsilon=.003f;
    // Signed inches select direction regardless of conflicting caller flags.
    // Cardinal, noncardinal and wrapped headings all use the captured compass pose.
    for(float heading : {0.f,90.f,180.f,270.f,37.f,-90.f,725.f}) {
        for(float inches : {-4.f,4.f}) {
            fixture::reset(); fixture::directCall=true; fixture::position={11,-7,heading};
            lemlib::MoveToPointParams p;
            p.forwards=inches<0; p.maxSpeed=70; p.minSpeed=12; p.earlyExitRange=.5f;
            p.pidSelector=1; p.clampDistance=false; p.chasePoint=true;
            c.driveStraight(inches,1200,p);
            const auto& request=fixture::captured;
            assert(fixture::intercepted==1 && fixture::writes==0 && !c.locked);
            assert(request.kind==motiontest::Kind::Point && request.timeoutMs==1200);
            assert(request.forwards==(inches>0) && !request.chasePoint && !request.clampDistance);
            assert(request.holdHeading && std::fabs(request.target.heading-heading)<epsilon);
            assert(request.maxSpeed==70 && request.minSpeed==12 && request.earlyExitRange==.5f && request.pidSelector==1);
            const float radians=lemlib::degToRad(heading);
            assert(std::fabs(request.target.x-(11+inches*std::sin(radians)))<epsilon);
            assert(std::fabs(request.target.y-(-7+inches*std::cos(radians)))<epsilon);
        }
    }
    for(float direction : {-1.f,1.f}) {
        // Coast/yaw between the API snapshot and acquiring motion ownership may
        // not redefine the locked heading from the new position to the target.
        fixture::reset(); fixture::position.theta=90;
        fixture::onAcquire=[] { fixture::position={0,1,95}; };
        c.driveStraight(4*direction,20,{},false);
        assert(std::fabs(fixture::outputs.front().heading+5)<epsilon);
        assert(std::fabs(fixture::outputs.front().error-4*direction)<epsilon);
        // Cross-track slip does not become extra requested forward distance;
        // yaw perturbations trigger heading correction toward the starting nose.
        fixture::reset();
        fixture::poseAt=[direction](unsigned t) {
            if(t==10) fixture::position={2,direction,10};
            if(t==20) fixture::position={3,3*direction,10};
            if(t>=30) fixture::position={3,5*direction,10};
        };
        c.driveStraight(4*direction,40,{.clampDistance=false},false);
        assert(fixture::outputs.size()==4 && fixture::outcome==Exit::TimedOut);
        assert(std::fabs(fixture::outputs[1].error-3*direction)<epsilon);
        assert(std::fabs(fixture::outputs[2].error-direction)<epsilon);
        assert(std::fabs(fixture::outputs[3].error+direction)<epsilon);
        for(unsigned i=1;i<fixture::outputs.size();++i)
            assert(std::fabs(fixture::outputs[i].heading+10)<epsilon);
        const auto last=fixture::outputs.back();
        assert((last.left+last.right)*direction<0); // Overshoot reverses drive, not heading.
        assert(fixture::left==0 && fixture::right==0 && !c.locked);

        // Early exit is based on crossing the along-track endpoint band, not radius.
        fixture::reset();
        fixture::poseAt=[direction](unsigned) {fixture::position={8,3.5f*direction,0};};
        c.driveStraight(4*direction,100,{.minSpeed=10,.earlyExitRange=1},false);
        assert(fixture::outcome==Exit::EarlyExit && fixture::now==10 && !c.locked);
        // Likewise settling permits lateral slip: this function is not XY recovery.
        fixture::reset();
        fixture::poseAt=[direction](unsigned) {fixture::position={8,4*direction,0};};
        c.driveStraight(4*direction,500,{},false);
        assert(fixture::outcome==Exit::SmallSettle && fixture::now==120 && !c.locked);

        // Near-end slowdown also uses along-track remainder despite large sideways error.
        fixture::reset();
        fixture::poseAt=[direction](unsigned t) {
            fixture::position={10,(t==10 ? 23.f : 23.8f)*direction,0};
        };
        c.driveStraight(24*direction,30,{},false);
        assert(fixture::outputs.size()==3);
        for(unsigned i=1;i<fixture::outputs.size();++i)
            assert(std::fabs((fixture::outputs[i].left+fixture::outputs[i].right)/2)<=6.001f);
        // Pure sideways travel at fixed forward progress must produce the
        // same commands as no travel, regardless of the configured gains.
        fixture::reset();
        c.driveStraight(24*direction,100,{},false);
        const auto stationary = fixture::outputs;
        assert(fixture::outcome==Exit::TimedOut && stationary.size()==10);
        assert(stationary.back().left*direction>0 && stationary.back().right*direction>0);
        fixture::reset(); fixture::poseAt=[](unsigned) {fixture::position={100,0,0};};
        c.driveStraight(24*direction,100,{},false);
        assert(fixture::outcome==Exit::TimedOut && fixture::outputs.size()==stationary.size());
        for(unsigned i=0;i<stationary.size();++i) {
            assert(std::fabs(fixture::outputs[i].left-stationary[i].left)<epsilon);
            assert(std::fabs(fixture::outputs[i].right-stationary[i].right)<epsilon);
            assert(std::fabs(fixture::outputs[i].error-stationary[i].error)<epsilon);
        }
    }
    // Zero distance cannot spin or translate; no-op still leaves the motion owner free.
    fixture::reset(); fixture::position={3,4,37}; c.driveStraight(0,500,{},false);
    assert(fixture::peakCommand<epsilon && fixture::left==0 && fixture::right==0 && !c.locked);
    for(float invalid : {NAN,INFINITY,-INFINITY}) {
        fixture::reset(); c.driveStraight(invalid,100,{},false);
        assert(fixture::outcome==Exit::ExecutionFault && fixture::writes==0 && !c.locked);
    }
    fixture::reset(); fixture::enabled=false; c.driveStraight(4,100,{},false);
    assert(fixture::outcome==Exit::Cancelled && fixture::writes==0 && !c.locked);
    for(bool fault : {false,true}) {
        fixture::reset(); if(fault) fixture::faultAt=20; else fixture::cancelAt=20;
        c.driveStraight(4,1000,{},false);
        assert(fixture::outcome==(fault ? Exit::SensorFault : Exit::Cancelled));
        assert(fixture::writes==2 && fixture::left==0 && fixture::right==0 && !c.locked);
    }
    fixture::reset(); c.driveStraight(4,100); // Unmanaged async is still not authorized.
    assert(fixture::outcome==Exit::Cancelled && fixture::writes==0 && !c.locked);
    motiontest::MotionRequest request; request.holdHeading=true;
    assert(!motiontest::validRequest(request)); // Holding a heading requires fixed-line mode.
    request.chasePoint=false; assert(motiontest::validRequest(request));
    request.kind=motiontest::Kind::Turn; assert(!motiontest::validRequest(request));
}
void testPointFacingTurn(lemlib::Chassis& c) {
    using motiontest::Exit;
    for (const auto point : {lemlib::Pose{0,10,0}, lemlib::Pose{10,0,90},
                             lemlib::Pose{0,-10,180}, lemlib::Pose{-10,0,270}}) {
        for (bool forwards : {true,false}) {
            fixture::reset(); fixture::directCall=true;
            lemlib::TurnToPointParams p;
            p.forwards=forwards; p.direction=lemlib::AngularDirection::CCW_COUNTERCLOCKWISE;
            p.maxSpeed=70; p.minSpeed=10; p.earlyExitRange=3; p.pidSelector=3;
            c.turnToPoint(point.x,point.y,650,p);
            assert(fixture::intercepted==1 && fixture::writes==0 && !c.locked);
            const auto& request=fixture::captured;
            const float expected=std::fmod(point.theta+(forwards?0:180),360);
            assert(std::fabs(request.target.heading-expected)<0.001f);
            assert(request.kind==motiontest::Kind::Turn && request.timeoutMs==650);
            assert(request.direction==2 && request.maxSpeed==70 && request.minSpeed==10);
            assert(request.earlyExitRange==3 && request.pidSelector==3);
        }
    }
    fixture::reset(); fixture::directCall=true; fixture::position={5,-14.5f,180};
    c.turnToPoint(20,-2,1500,{.forwards=false});
    assert(std::fabs(fixture::captured.target.heading-230.1944f)<0.001f);
    fixture::reset(); fixture::directCall=true;
    c.turnToPoint(0,10,1000,{.shortTurn=true,.pidSelector=3});
    assert(fixture::captured.pidSelector==1);
    fixture::reset(); c.turnToPoint(10,0,20,{},false);
    assert(fixture::outcome==Exit::TimedOut && fixture::writes>0 && !c.locked);
    fixture::reset(); fixture::cancelAt=30; c.turnToPoint(10,0,1000,{},false);
    assert(fixture::outcome==Exit::Cancelled && fixture::left==0 && fixture::right==0 && !c.locked);
    fixture::reset(); fixture::faultAt=30; c.turnToPoint(10,0,1000,{},false);
    assert(fixture::outcome==Exit::SensorFault && fixture::left==0 && fixture::right==0);
    fixture::reset(); fixture::enabled=false; c.turnToPoint(10,0,1000);
    assert(fixture::writes==0);
    fixture::reset(); c.turnToPoint(INFINITY,0,1000,{},false);
    assert(fixture::outcome==Exit::ExecutionFault && !c.locked && fixture::left==0);
    // Re-aim: the target follows the point as the pose moves during the turn.
    // Facing (10,0) from (0,0) at heading 90 is already on target. If the
    // robot is displaced to (10,10) mid-turn the bearing becomes 180: a fixed
    // heading would still settle, the aimed turn must keep working and time out.
    fixture::reset(); fixture::position={0,0,90};
    fixture::poseAt=[](unsigned t){ if(t>=50) fixture::position={10,10,90}; };
    c.turnToPoint(10,0,400,{},false);
    assert(fixture::outcome==Exit::TimedOut && fixture::writes>0);
    fixture::reset(); fixture::position={0,0,90};
    fixture::poseAt=[](unsigned t){ if(t>=50) fixture::position={10,10,90}; };
    c.turnToHeading(90,400,{},false);
    assert(fixture::outcome==Exit::SmallSettle);
    // ...and it settles as soon as the robot actually faces the moved bearing.
    fixture::reset(); fixture::position={0,0,90};
    fixture::poseAt=[](unsigned t){ if(t>=50) fixture::position={10,10,180}; };
    c.turnToPoint(10,0,1000,{},false);
    assert(fixture::outcome==Exit::SmallSettle);
    // The worker request carries the point so runMotion can re-aim too.
    fixture::reset(); fixture::directCall=true;
    c.turnToPoint(20,-2,1500,{.forwards=false});
    assert(fixture::captured.aimAtPoint && !fixture::captured.aimForwards);
    assert(fixture::captured.target.x==20 && fixture::captured.target.y==-2);
}
void testSwingMotion(lemlib::Chassis& c) {
    using motiontest::Exit;
    using lemlib::DriveSide;
    fixture::reset(); fixture::directCall=true;
    c.swingToHeading(180,DriveSide::LEFT,1000,{.maxSpeed=127},false);
    assert(fixture::intercepted==1 && fixture::writes==0 && !c.locked);
    assert(fixture::captured.kind==motiontest::Kind::Swing && fixture::captured.lockedSide==0);
    assert(fixture::captured.target.heading==180 && fixture::captured.timeoutMs==1000);
    for(auto side : {DriveSide::LEFT,DriveSide::RIGHT}) {
        fixture::reset(); fixture::position.theta=300;
        c.swingToHeading(180,side,20,{},false);
        assert(fixture::outcome==Exit::TimedOut && !c.locked && fixture::left==0 && fixture::right==0);
        if(side==DriveSide::LEFT) assert(fixture::firstLeft==0 && fixture::firstRight>0);
        else assert(fixture::firstRight==0 && fixture::firstLeft<0);
        fixture::reset();fixture::cancelAt=30;c.swingToHeading(90,side,1000,{},false);
        assert(fixture::outcome==Exit::Cancelled && !c.locked && fixture::writes==3);
        fixture::reset();fixture::faultAt=30;c.swingToHeading(90,side,1000,{},false);
        assert(fixture::outcome==Exit::SensorFault && !c.locked && fixture::left==0 && fixture::right==0);
    }
    fixture::reset();c.swingToHeading(0,DriveSide::LEFT,1000,{},false);
    assert(fixture::outcome==Exit::SmallSettle && !c.locked);
    fixture::reset();fixture::position.theta=1.5f;c.swingToHeading(0,DriveSide::LEFT,1000,{},false);
    assert(fixture::outcome==Exit::LargeSettle && !c.locked);
    fixture::reset();fixture::position.theta=300;
    fixture::poseAt=[](unsigned t) { if(t>=20) fixture::position.theta=179; };
    c.swingToHeading(180,DriveSide::LEFT,1000,{.minSpeed=30},false);
    assert(fixture::outcome==Exit::EarlyExit && !c.locked);
    fixture::reset();fixture::acquisitionFailure=true;c.swingToHeading(90,DriveSide::LEFT,1000,{},false);
    assert(fixture::outcome==Exit::ExecutionFault && fixture::writes==0);
    fixture::reset();fixture::cancelAfterAcquire=true;c.swingToHeading(90,DriveSide::LEFT,1000,{},false);
    assert(fixture::outcome==Exit::Cancelled && fixture::writes==0 && !c.locked);
    fixture::reset();fixture::position.theta=NAN;c.swingToHeading(90,DriveSide::LEFT,1000,{},false);
    assert(fixture::outcome==Exit::ExecutionFault && fixture::writes==0 && !c.locked);
    fixture::reset();c.swingToHeading(90,DriveSide::LEFT,1000,{},true);
    assert(fixture::outcome==Exit::Cancelled && fixture::writes==0);
    motiontest::MotionRequest r; r.kind=motiontest::Kind::Swing;
    assert(motiontest::validRequest(r));r.lockedSide=2;assert(!motiontest::validRequest(r));
}
void testPoseMotion(lemlib::Chassis& c) {
    testSwingMotion(c);
    using motiontest::Exit;
    fixture::reset();c.moveToPose(0,0,0,1000,{},false);
    assert(fixture::outcome==Exit::SmallSettle && !c.locked && fixture::left==0 && fixture::now==100);
    fixture::reset();c.moveToPose(0,0.6f,1.5f,1000,{},false);
    assert(fixture::outcome==Exit::LargeSettle && fixture::now==500);
    // Cross-track error cannot disappear merely because its forward projection is zero.
    // 4 in sits outside the team's 3 in large-settle band (motion_config::linear).
    fixture::reset();fixture::position.x=4;c.moveToPose(0,0,0,600,{},false);
    assert(fixture::outcome==Exit::TimedOut);
    fixture::reset();c.moveToPose(0,0,90,20,{},false);
    assert(fixture::outcome==Exit::TimedOut && fixture::firstLeft>0 && fixture::firstRight<0);
    lemlib::MoveToPoseParams reverse;reverse.forwards=false;
    fixture::reset();fixture::position.theta=90;c.moveToPose(0,0,90,1000,reverse,false);
    assert(fixture::outcome==Exit::SmallSettle); // Public heading is NOSE, not reverse travel.
    fixture::reset();fixture::position.theta=90;c.moveToPose(-24,0,90,10,reverse,false);
    assert(fixture::firstLeft<0 && fixture::firstRight<0 && std::fabs(fixture::firstLeft-fixture::firstRight)<0.01f);
    lemlib::MoveToPoseParams limited;limited.maxSpeed=20;
    fixture::reset();c.moveToPose(0,1,90,100,limited,false);
    assert(fixture::peakCommand<=20.001f && fixture::outcome==Exit::TimedOut);
    // Actual controller: route-only drift 2 -> 8 doubles the curvature-limited
    // forward command ceiling, not the PID gains or physical robot speed.
    lemlib::MoveToPoseParams corner;corner.horizontalDrift=2;
    fixture::reset();c.moveToPose(10,10,0,200,corner,false);
    const float slowerCorner=fixture::peakLinear;
    corner.horizontalDrift=8;
    fixture::reset();c.moveToPose(10,10,0,200,corner,false);
    assert(fixture::peakLinear>slowerCorner*1.99f && fixture::peakLinear<slowerCorner*2.01f);
    assert(fixture::peakCommand<=127.001f);
    fixture::reset();c.moveToPose(0,24,0,100,{},false);
    assert(fixture::firstLeft>0 && fixture::firstRight>0 && fixture::outcome==Exit::TimedOut);
    // Leave a previously satisfied position window before heading arrives.
    fixture::reset();fixture::position.theta=10;
    fixture::poseAt=[](unsigned t) { if(t>=150) fixture::position={4,0,0}; if(t>=350) fixture::position={0,0,0}; }; // 4 in: outside the 3 in band
    c.moveToPose(0,0,0,1000,{},false);
    assert(fixture::outcome==Exit::SmallSettle && fixture::now==450);
    // Likewise, a previously satisfied heading window must be reacquired.
    fixture::reset();fixture::position.x=4;
    fixture::poseAt=[](unsigned t) { if(t>=150) fixture::position={0,0,10}; if(t>=350) fixture::position={0,0,0}; };
    c.moveToPose(0,0,0,1000,{},false);
    assert(fixture::outcome==Exit::SmallSettle && fixture::now==450);
    fixture::reset();fixture::cancelAt=30;c.moveToPose(0,24,0,1000,{},false);
    assert(fixture::outcome==Exit::Cancelled && !c.locked && fixture::left==0 && fixture::writes==3);
    fixture::reset();fixture::faultAt=30;c.moveToPose(0,24,0,1000,{},false);
    assert(fixture::outcome==Exit::SensorFault && !c.locked && fixture::right==0);
    fixture::reset();fixture::cancelAfterAcquire=true;c.moveToPose(0,24,0,1000,{},false);
    assert(fixture::outcome==Exit::Cancelled && !c.locked && fixture::writes==0);
    fixture::reset();fixture::acquisitionFailure=true;c.moveToPose(0,24,0,1000,{},false);
    assert(fixture::outcome==Exit::ExecutionFault && !c.locked);
    fixture::reset();fixture::stopAckFailure=true;c.moveToPose(0,0,0,1000,{},false);
    assert(fixture::outcome==Exit::ExecutionFault && !c.locked);
    fixture::reset();fixture::position.x=NAN;c.moveToPose(0,0,0,1000,{},false);
    assert(fixture::outcome==Exit::ExecutionFault && !c.locked && fixture::writes==0);
    fixture::reset();c.moveToPose(0,24,0,1000,{},true);
    assert(fixture::outcome==Exit::Cancelled && fixture::writes==0 && !c.locked);
    fixture::reset();fixture::enabled=false;c.moveToPose(0,24,0,1000,{},false);
    assert(fixture::outcome==Exit::Cancelled && fixture::writes==0);
    fixture::reset();c.moveToPose(0,0,0,1000,{},false);
    assert(fixture::outcome==Exit::SmallSettle && !c.locked); // Reuse after cancellation/fault.
    fixture::reset();limited.lead=NAN;c.moveToPose(0,0,0,1000,limited,false);
    assert(fixture::outcome==Exit::ExecutionFault && !c.locked);
}
void testClawGeometry() {
    for(float h : {0.f,90.f,180.f,270.f,-90.f,450.f,1080.f,35.f}) {
        motiontest::Pose claw{-24,-48,h};
        const auto center=auton_geometry::robotPoseForClaw(claw);
        const auto restored=auton_geometry::clawPoseForRobot(center);
        assert(std::hypot(restored.x-claw.x,restored.y-claw.y)<0.0001f);
        assert(restored.heading==h);
    }
    const auto startClaw=auton_geometry::clawPoseForRobot({-6.75f,-63.75f,180});
    assert(std::fabs(startClaw.x+6.75f)<0.0001f && std::fabs(startClaw.y+54.75f)<0.0001f);
    const auto center=auton_geometry::robotPoseForClaw({-24,-48,90});
    assert(std::fabs(center.x+15)<0.0001f && std::fabs(center.y+48)<0.0001f);
    motiontest::MotionResult result;result.request.kind=motiontest::Kind::Pose;
    result.request.target=center;result.end=center;
    auton_geometry::reportClaw(result);assert(result.clawError<0.0001f);
    result.end.heading+=2;auton_geometry::reportClaw(result);
    assert(result.clawError>0.31f && result.clawError<0.32f); // Heading lever-arm error is real.
}
int main() {
    using motiontest::Exit;
    for(auto nominal : {Exit::SmallSettle,Exit::LargeSettle,Exit::EarlyExit,Exit::TimedOut,Exit::Cancelled}) {
        assert(motiontest::prioritizeExit(nominal,Exit::ExecutionFault)==Exit::ExecutionFault);
        assert(motiontest::prioritizeExit(Exit::SensorFault,nominal)==Exit::SensorFault);
    }
    lemlib::Chassis c;
    testDriveStraight(c);
    testPointApproachHeadingHold(c);
    testChainedPointAndTurn(c);
    fixture::reset();fixture::directCall=true;
    c.moveToPoint(-6.75f,-60,1500,{.forwards=false,.maxSpeed=127});
    assert(fixture::intercepted==1 && fixture::writes==0 && !c.locked);
    assert(fixture::captured.kind==motiontest::Kind::Point && !fixture::captured.forwards);
    assert(fixture::captured.target.x==-6.75f && fixture::captured.target.y==-60 && fixture::captured.timeoutMs==1500);
    c.turnToHeading(145.4915f,1500,{.maxSpeed=127,.pidSelector=0});
    assert(fixture::intercepted==2 && fixture::writes==0 && !c.locked);
    assert(fixture::captured.kind==motiontest::Kind::Turn && fixture::captured.target.heading==145.4915f);
    assert(fixture::captured.pidSelector==0 && fixture::captured.maxSpeed==127);
    testPointFacingTurn(c); testClawGeometry(); testPoseMotion(c);
    fixture::reset(); fixture::stopAckFailure=true;c.turnToHeading(0,1000,{},false);
    assert(fixture::outcome==Exit::ExecutionFault && !c.locked);
    fixture::reset(); fixture::stopAckFailure=true;c.moveToPoint(0,24,100,{},false);
    assert(fixture::outcome==Exit::ExecutionFault && !c.locked);
    fixture::reset(); c.turnToHeading(0,1000,{},false); assert(fixture::outcome==Exit::SmallSettle && !c.locked);
    fixture::reset(); c.turnToHeading(2,1000,{},false); assert(fixture::outcome==Exit::LargeSettle);
    fixture::reset(); c.turnToHeading(90,100,{},false); assert(fixture::outcome==Exit::TimedOut);
    fixture::reset(); lemlib::TurnToHeadingParams p;p.minSpeed=5;p.earlyExitRange=10;
    c.turnToHeading(5,1000,p,false);assert(fixture::outcome==Exit::EarlyExit);
    fixture::reset(); c.moveToPoint(0,0,1000,{},false);assert(fixture::outcome==Exit::SmallSettle);
    // team bands: small 1 in, large 3 in (motion_config::linear)
    fixture::reset(); c.moveToPoint(0,2.0f,1000,{},false);assert(fixture::outcome==Exit::LargeSettle);
    fixture::reset(); c.moveToPoint(0,4.0f,1000,{},false);assert(fixture::outcome==Exit::TimedOut);
    fixture::reset(); c.moveToPoint(0,24,100,{},false);assert(fixture::outcome==Exit::TimedOut);
    // whenWithin: one-shot hook fires once the live distance to target is <= N, before the motion ends, then clears
    fixture::reset(); fixture::hookFired=0;
    fixture::poseAt=[](unsigned t){ fixture::position={0,std::min(24.0f,t*0.2f),0}; };
    motiontest::whenWithin(4,[]{ fixture::hookFired=fixture::writes; });
    c.moveToPoint(0,24,2000,{},false);
    assert(fixture::hookFired>0 && fixture::hookFired<fixture::writes && motiontest::hookAction.load()==nullptr);
    fixture::reset(); fixture::hookFired=0; fixture::poseAt=[](unsigned t){ fixture::position={0,std::min(24.0f,t*0.2f),0}; };
    motiontest::whenWithin(4,[]{ fixture::hookFired=999; });
    c.moveToPoint(0,24,60,{},false); // times out 12 in short: never fires, still cleared
    assert(fixture::hookFired==0 && motiontest::hookAction.load()==nullptr && fixture::outcome==Exit::TimedOut);
    motiontest::whenWithin(1,[]{ fixture::hookFired=5; }); motiontest::reportRemaining(2); assert(fixture::hookFired==0);
    motiontest::reportRemaining(1); assert(fixture::hookFired==5 && motiontest::hookAction.load()==nullptr);
    motiontest::reportRemaining(0); assert(fixture::hookFired==5); // one-shot
    // after(): timed one-shots serviced by the output task; due order independent of arming order
    motiontest::clearTimed(); fixture::hookFired=0;
    assert(motiontest::armAfter(300,[]{ fixture::hookFired+=1; }) && motiontest::armAfter(100,[]{ fixture::hookFired+=10; }));
    assert(motiontest::serviceTimed(99)==0 && fixture::hookFired==0);
    assert(motiontest::serviceTimed(100)==1 && fixture::hookFired==10);
    assert(motiontest::serviceTimed(250)==0 && motiontest::serviceTimed(300)==1 && fixture::hookFired==11);
    assert(motiontest::serviceTimed(1000)==0); // each fires once
    for(int i=0;i<motiontest::TIMED_SLOTS;++i) assert(motiontest::armAfter(50+i,[]{ fixture::hookFired+=100; }));
    assert(!motiontest::armAfter(50,[]{ fixture::hookFired+=100; })); // all slots busy
    motiontest::clearTimed(); assert(motiontest::serviceTimed(5000)==0 && fixture::hookFired==11); // cleared: none fire
    assert(!motiontest::armAfter(1,nullptr));
    motiontest::armAfter(0xfffffff0u,[]{ fixture::hookFired+=1; }); // due across the millis rollover
    assert(motiontest::serviceTimed(0xffffffe0u)==0 && motiontest::serviceTimed(5)==1 && fixture::hookFired==12);
    fixture::reset(); fixture::cancelAt=30;c.turnToHeading(90,1000,{},false);
    assert(fixture::outcome==Exit::Cancelled && !c.locked && fixture::left==0 && fixture::writes==3);
    fixture::reset();c.turnToHeading(0,1000,{},false);assert(fixture::outcome==Exit::SmallSettle); // restart not required
    fixture::reset();fixture::faultAt=30;c.moveToPoint(0,24,1000,{},false);
    assert(fixture::outcome==Exit::SensorFault && !c.locked);
    fixture::reset();fixture::position.theta=std::numeric_limits<float>::quiet_NaN();c.turnToHeading(90,1000,{},false);
    assert(fixture::outcome==Exit::ExecutionFault && !c.locked);
    fixture::reset();fixture::acquisitionFailure=true;c.turnToHeading(90,1000,{},false);
    assert(fixture::outcome==Exit::ExecutionFault && !c.locked);
    fixture::reset();fixture::cancelAfterAcquire=true;c.moveToPoint(0,24,1000,{},false);
    assert(fixture::outcome==Exit::Cancelled && !c.locked && fixture::writes==0);
    fixture::reset(); c.turnToHeading(90,1000,{},true);assert(fixture::outcome==Exit::Cancelled && fixture::writes==0);
    for(int selector=0;selector<4;++selector) {
        fixture::reset();lemlib::TurnToHeadingParams settings;settings.pidSelector=selector;
        c.turnToHeading(10,10,settings,false);assert(!c.locked && fixture::outcome==Exit::TimedOut);
    }
    motiontest::Generation generation; auto token=generation.current(); assert(generation.matches(token));
    generation.invalidate();assert(!generation.matches(token));
    motiontest::Activity activity;assert(!activity.load());assert(activity.publish());assert(!activity.publish());
    assert(activity.take());assert(!activity.take());activity.release();assert(activity.publish());activity.take();activity.release();
    for(int i=0;i<11;++i) {
        auto e=static_cast<Exit>(i);assert(motiontest::continueAfter(e,motiontest::TimeoutPolicy::Abort)==motiontest::validExit(e));
        assert(motiontest::continueAfter(e,motiontest::TimeoutPolicy::Continue)==
               (motiontest::validExit(e)||e==Exit::TimedOut||motiontest::faultExit(e)));
    }
    motiontest::MotionRequest request;assert(motiontest::validRequest(request));
    request.timeoutMs=0;assert(!motiontest::validRequest(request));request.timeoutMs=5000;
    request.maxSpeed=NAN;assert(!motiontest::validRequest(request));
    request={}; request.kind=motiontest::Kind::Pose;assert(motiontest::validRequest(request));
    request.lead=1.1f;assert(!motiontest::validRequest(request));request.lead=.6f;
    request.horizontalDrift=-1;assert(!motiontest::validRequest(request));request.horizontalDrift=2;
    request.pidSelector=2;assert(!motiontest::validRequest(request));
    assert(motiontest::kindName(motiontest::Kind::Pose)==std::string("POSE"));
    motionlog::ReplayRequest replay;
    assert(motionlog::parseRequest("MTLIST",replay)&&replay.list);
    assert(motionlog::parseRequest("MTGET 2 0 8",replay)&&replay.run==2);
    for(const char* line:{"MOVE 1","MTGET 2 0 9","MTGET 0 0 1","MTGET 2 0 1 trailing","RESET","MTLIST extra"}) assert(!motionlog::parseRequest(line,replay));
    assert(motionlog::crc32("123456789")==0xcbf43926u);
    std::puts("Actual Point/Turn/Pose sources: geometry, reverse heading, current settle windows, exits, cancellation/reuse, sensor/numeric faults and bounded acquisition PASS");
}
