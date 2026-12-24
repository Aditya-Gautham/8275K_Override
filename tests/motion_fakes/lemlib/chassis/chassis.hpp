#pragma once
#include <cmath>
#include <optional>
#include <algorithm>
#include <functional>
#include "lemlib/pose.hpp"
#include "lemlib/pid.hpp"
#include "lemlib/exitcondition.hpp"
#include "lemlib/asset.hpp"
namespace lemlib { enum class AngularDirection { CW_CLOCKWISE, CCW_COUNTERCLOCKWISE, AUTO }; }
#include "lemlib/util.hpp"
#include "robot/motion_types.hpp"
namespace fixture {
extern bool enabled, healthy, acquisitionFailure, cancelAfterAcquire;
extern lemlib::Pose position;
extern float left, right;
extern std::function<void()> onAcquire;
}
namespace lemlib {
struct ControllerSettings { float kP,kI,kD,windupRange,smallError,smallErrorTimeout,largeError,largeErrorTimeout,slew; };
inline ControllerSettings convert(motion_config::Gains g) {
    return {g.p,g.i,g.d,g.windup,g.smallError,float(g.smallMs),g.largeError,float(g.largeMs),g.slew};
}
struct MoveToPointParams { bool forwards=true; float maxSpeed=127,minSpeed=0,earlyExitRange=0; int pidSelector=0; bool clampDistance=true,chasePoint=true; std::optional<float> lockedHeading=std::nullopt; };
struct MoveToPoseParams { bool forwards=true; float horizontalDrift=0,lead=0.6f,maxSpeed=127,minSpeed=0,earlyExitRange=0; int pidSelector=0; };
struct TurnToHeadingParams { AngularDirection direction=AngularDirection::AUTO; float maxSpeed=127,minSpeed=0,earlyExitRange=0; int pidSelector=0;
    bool aimAtPoint=false; float aimX=0,aimY=0; bool aimForwards=true; };
struct TurnToPointParams {
    bool forwards=true; AngularDirection direction=AngularDirection::AUTO;
    int maxSpeed=127,minSpeed=0; float earlyExitRange=0;
    bool shortTurn=false; int pidSelector=0,turnClamping=0;
};
enum class DriveSide { LEFT, RIGHT };
struct SwingToHeadingParams { AngularDirection direction=AngularDirection::AUTO; float maxSpeed=127,minSpeed=0,earlyExitRange=0; };
class Chassis {
public:
    bool motionRunning=false, locked=false;
    float distTraveled=0;
    unsigned released=0;
    ControllerSettings lateralSettings=convert(motion_config::linear), lateralSettingsCurve=convert(motion_config::linearCurve);
    ControllerSettings headingSettings=convert(motion_config::heading), headingSettingsCurve=convert(motion_config::headingCurve);
    struct { float horizontalDrift=2, trackWidth=12; } drivetrain;
    bool requestMotionStartBounded() {
        if(fixture::acquisitionFailure) return false;
        if(locked) return false;
        locked=true; motionRunning=true;
        if(fixture::onAcquire) fixture::onAcquire();
        if(fixture::cancelAfterAcquire) fixture::enabled=false;
        return true;
    }
    void endMotion() { locked=false; motionRunning=false; ++released; }
    Pose getPose(bool radians=false,bool standard=false) {
        auto p=fixture::position;
        if(standard) p.theta=float(M_PI_2)-p.theta*float(M_PI/180);
        else if(radians) p.theta*=float(M_PI/180);
        return p;
    }
    void moveToPoint(float,float,int,MoveToPointParams={},bool=true);
    void driveStraight(float,int,MoveToPointParams={},bool=true);
    void moveToPose(float,float,float,int,MoveToPoseParams={},bool=true);
    void turnToHeading(float,int,TurnToHeadingParams={},bool=true);
    void turnToPoint(float,float,int,TurnToPointParams={},bool=true);
    void swingToHeading(float,DriveSide,int,SwingToHeadingParams={},bool=true);
    void follow(const asset&,float,int,bool=true,bool=true);
    void follow(const asset&,float,int,pursuit::FollowOptions);
    void follow(const pursuit::Path&,float,int,bool,bool);
    void follow(const pursuit::Path&,float,int,pursuit::FollowOptions,bool);
};
}
