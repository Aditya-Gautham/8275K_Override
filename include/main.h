/**
 * \file main.h
 *
 * 8275K — V5RC Override (2026-27).
 *
 * Global device declarations live here; definitions are in main.cpp and all
 * ports/geometry come from robot/config.hpp. Conventions (units, field frame,
 * heading) are documented at the top of robot/config.hpp.
 */

#ifndef _PROS_MAIN_H_
#define _PROS_MAIN_H_

#define PROS_USE_SIMPLE_NAMES
#define PROS_USE_LITERALS

#include "api.h"

#include "lemlib/api.hpp"

#include "autons.h"

/**
 * PROS competition callback declarations. Never call autonomous() from driver
 * control, a UI callback, or a logging connection.
 */
#ifdef __cplusplus
extern "C" {
#endif
void autonomous(void);
void initialize(void);
void disabled(void);
void competition_initialize(void);
void opcontrol(void);
#ifdef __cplusplus
}
#endif

#ifdef __cplusplus
#include "robot/config.hpp"
#include "robot/mode.hpp"
#include "subsystems/toggle_pistons.hpp"
#include "robot/pod_spin.hpp"

class DistanceOdom;
namespace robot::subsystems { class Claw; class RatchetClaw; }

// global devices (defined in main.cpp)
extern pros::Controller controller;
extern lemlib::Chassis chassis;
extern pros::Imu imu;
extern pros::Rotation verticalEnc;
extern pros::Rotation horizontalEnc;
extern pros::MotorGroup leftMotors;
extern pros::MotorGroup rightMotors;
extern DistanceOdom distanceOdom;
extern robot::subsystems::Claw manualClaw;
extern robot::subsystems::RatchetClaw ratchetClaw;
extern robot::subsystems::TogglePistons togglePistons;

namespace robot {
bool odometryReady(); // live tracking, possibly provisional/calibration-only
bool navigationReady();
// Calibration benchmarks only (in-place Turn 90/135/180 CW): lets chassis motion
// run on provisional odometry (ODOMETRY_CALIBRATION_ENABLED) while
// ODOMETRY_GEOMETRY_VALIDATED is still false. runRoutine sets and clears it.
void setCalibrationRun(bool active);
/** Raw pod travel + gyro heading, exactly as odometry reads them (Pod Offset Spin). */
pod_spin::Sample podSample();
/** Distance sensor by cfg::DistanceSensorId index (DS_FRONT/BACK/LEFT/RIGHT). */
pros::Distance* distanceSensor(int id);
} // namespace robot
#endif

#endif // _PROS_MAIN_H_
