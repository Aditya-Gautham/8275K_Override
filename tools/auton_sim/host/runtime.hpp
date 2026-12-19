#pragma once
#include "main.h"
#include "robot/motion_runner.hpp"
#include "subsystems/cascade.hpp"
#include "cascade/height_release.hpp"
#include <stdexcept>
#include <string>

// Historical scoring for sim replay only; this API does not exist on the robot.
namespace cascade_bringup {
struct LowerToBottomOptions {
    double openClawBelowIn = cascade_estimation::unavailable;
};
bool startLowerToBottom(uint32_t timeoutMs, LowerToBottomOptions options);
ReleaseStatus clawReleaseStatus();
const char* releaseStatusName(ReleaseStatus status);
bool waitForClawRelease();
}

extern lemlib::Chassis chassis;
using lemlib::DriveSide;
using lemlib::AngularDirection;
namespace sim {
extern unsigned now;
extern int line;
void mark(int sourceLine);
template<class F> decltype(auto) invoke(int sourceLine, F&& f) { mark(sourceLine); return f(); }
void event(const char* type, const std::string& text, const char* state="");
void initialize(double driveScale, double liftUp, double liftDown, unsigned limitMs, double responseMs,
                bool dockingEnabled=false, double dockX=58.8, double dockY=-11.3);
void finishRun();
void cancelMotion();
void enableCollisionPhysics(double startDx, double startDy);
void frame();
void delay(unsigned ms);
[[noreturn]] void unsupported(const char* name);
struct Claw {
    bool closed=true;
    void open(); void close(); void toggle() { closed ? open() : close(); }
    // Robot commands are nonblocking. Playback models grasp/release intent,
    // not motor current, ratchet backlash, or position confirmation.
    bool intake() { close(); return true; }
    bool outtake() { open(); return true; }
    void stop() { event("claw-stop", "Stopped claw motor command; jaw state unchanged"); }
};
struct Superstructure {
    Claw& claw();
};
struct Toggles {
    bool deployed=false;
    void raise(); void deploy(); void toggle() { deployed ? raise() : deploy(); }
};
struct DistanceOdom { void syncToPods() { event("sync", "Odometry synchronization (ideal sensors)"); } };
}
extern sim::Claw manualClaw;
extern sim::Superstructure superstructure;
extern sim::Toggles togglePistons;
extern sim::DistanceOdom distanceOdom;
namespace ui {
inline bool setupPoseArmed() { return false; }
inline void clearAutonPoseReport() {}
inline void reportAutonPose(float,float,float) {}
}
// These are host implementations of the route's runtime helpers, not the
// hardware initialization code. Source-defined route helpers are compiled too.
inline void startPose(float x,float y,float h) { chassis.setPose(x,y,h); }
inline bool waitAuton(unsigned ms) { sim::delay(ms); return true; }
inline bool routeReady() { return true; }
inline int wallReset() { sim::unsupported("wallReset: distance-sensor model not implemented"); }
