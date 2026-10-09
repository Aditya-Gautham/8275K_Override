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
 * Prototypes for the competition control tasks are redefined here to ensure
 * that they can be called from user code (i.e. calling autonomous from a
 * button press in opcontrol() for testing purposes).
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

class DistanceOdom;

// global devices (defined in main.cpp)
extern pros::Controller controller;
extern lemlib::Chassis chassis;
extern pros::Imu imu;
extern pros::Rotation verticalEnc;
extern pros::Rotation horizontalEnc;
extern pros::MotorGroup leftMotors;
extern pros::MotorGroup rightMotors;
extern pros::Motor intake;
extern pros::MotorGroup cascade; // both cascade lift motors
extern pros::Motor wrist;
extern pros::Motor klaw;
extern pros::Rotation liftRotation;
extern DistanceOdom distanceOdom;

namespace robot {
/** Distance sensor by cfg::DistanceSensorId index (DS_FRONT/BACK/LEFT/RIGHT). */
pros::Distance* distanceSensor(int id);
} // namespace robot
#endif

#endif // _PROS_MAIN_H_
