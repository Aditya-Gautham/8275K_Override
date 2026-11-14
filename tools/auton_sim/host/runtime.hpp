#pragma once
#include "main.h"
#include "robot/motion_runner.hpp"
#include "subsystems/cascade.hpp"
#include <stdexcept>
#include <string>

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
void enableCollisionPhysics();
void frame();
void delay(unsigned ms);
[[noreturn]] void unsupported(const char* name);
struct Claw {
    bool closed=true;
    void open(); void close(); void toggle() { closed ? open() : close(); }
};
struct Toggles {
    bool deployed=false;
    void raise(); void deploy(); void toggle() { deployed ? raise() : deploy(); }
};
struct DistanceOdom { void syncToPods() { event("sync", "Odometry synchronization (ideal sensors)"); } };
}
extern sim::Claw manualClaw;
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
