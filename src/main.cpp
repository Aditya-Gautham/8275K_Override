#include "main.h"

#include <vector>

#include "robot/config.hpp"
#include "robot/distance_odom.hpp"
#include "robot/lift.hpp"
#include "robot/screen_ui.hpp"

// ===========================================================================
// Devices — every port and dimension comes from robot/config.hpp
// ===========================================================================

pros::Controller controller(pros::E_CONTROLLER_MASTER);

pros::Motor intake(cfg::INTAKE_MOTOR_PORT);
pros::MotorGroup cascade(std::vector<std::int8_t>(std::begin(cfg::CASCADE_MOTOR_PORTS),
                                                  std::end(cfg::CASCADE_MOTOR_PORTS)));
pros::Motor wrist(cfg::WRIST_MOTOR_PORT);
pros::Motor klaw(cfg::KLAW_MOTOR_PORT);

pros::MotorGroup leftMotors(
    std::vector<std::int8_t>(std::begin(cfg::LEFT_MOTOR_PORTS), std::end(cfg::LEFT_MOTOR_PORTS)),
    pros::MotorGearset::blue);
pros::MotorGroup rightMotors(
    std::vector<std::int8_t>(std::begin(cfg::RIGHT_MOTOR_PORTS), std::end(cfg::RIGHT_MOTOR_PORTS)),
    pros::MotorGearset::blue);

// 11W-only groups for odometry math — the 5.5W middles misreport position
// inside motor groups (LemLib #186), so they never feed a measurement.
pros::MotorGroup leftTracking(std::vector<std::int8_t>(std::begin(cfg::LEFT_TRACKING_MOTOR_PORTS),
                                                       std::end(cfg::LEFT_TRACKING_MOTOR_PORTS)),
                              pros::MotorGearset::blue);
pros::MotorGroup rightTracking(
    std::vector<std::int8_t>(std::begin(cfg::RIGHT_TRACKING_MOTOR_PORTS),
                             std::end(cfg::RIGHT_TRACKING_MOTOR_PORTS)),
    pros::MotorGearset::blue);

pros::Imu imu(cfg::IMU_PORT);

pros::Rotation liftRotation(cfg::LIFT_ROTATION_PORT); // cascade height (robot/lift.hpp)

pros::Rotation verticalEnc(cfg::VERTICAL_POD_PORT);
pros::Rotation horizontalEnc(cfg::HORIZONTAL_POD_PORT);

lemlib::TrackingWheel vertical(&verticalEnc, cfg::POD_WHEEL_DIAMETER, cfg::VERTICAL_POD_OFFSET);
lemlib::TrackingWheel horizontal(&horizontalEnc, cfg::POD_WHEEL_DIAMETER,
                                 cfg::HORIZONTAL_POD_OFFSET);

// pods-removed fallback: left/right 11W motor encoders as tracking wheels
lemlib::TrackingWheel motorTrackLeft(&leftTracking, cfg::DRIVE_WHEEL_DIAMETER,
                                     -cfg::TRACK_WIDTH / 2, cfg::DRIVE_WHEEL_RPM);
lemlib::TrackingWheel motorTrackRight(&rightTracking, cfg::DRIVE_WHEEL_DIAMETER,
                                      cfg::TRACK_WIDTH / 2, cfg::DRIVE_WHEEL_RPM);

// distance sensors, indexed by cfg::DistanceSensorId (F, B, L, R)
pros::Distance distanceFront(cfg::DISTANCE_SENSORS[cfg::DS_FRONT].port);
pros::Distance distanceBack(cfg::DISTANCE_SENSORS[cfg::DS_BACK].port);
pros::Distance distanceLeft(cfg::DISTANCE_SENSORS[cfg::DS_LEFT].port);
pros::Distance distanceRight(cfg::DISTANCE_SENSORS[cfg::DS_RIGHT].port);

static pros::Distance* const kDistanceSensors[cfg::DS_COUNT] = {&distanceFront, &distanceBack,
                                                                &distanceLeft, &distanceRight};

pros::Distance* robot::distanceSensor(int id) { return kDistanceSensors[id]; }

// ===========================================================================
// Chassis — PID gains. Lateral and angular were measured on the Override
// drivetrain on 2026-08-08; heading is still a Push Back carry-over.
// ===========================================================================

lemlib::Drivetrain drivetrain(&leftMotors, &rightMotors, cfg::TRACK_WIDTH,
                              cfg::DRIVE_WHEEL_DIAMETER, cfg::DRIVE_WHEEL_RPM,
                              cfg::HORIZONTAL_DRIFT);

// lateral motion controller
// Measured 2026-08-08 (24 in moves): zero overshoot up to kP 6.38, and every
// step up to it still improved — the sweep stopped here, so the optimum may
// be somewhat higher. Retune by hand if 24 in moves fall short.
lemlib::ControllerSettings linearController(4.1, // kP
                                            0, // kI
                                            4, // kD
                                            0, // anti windup
                                            1, // small error range, in
                                            100, // small error timeout, ms
                                            3, // large error range, in
                                            300, // large error timeout, ms
                                            15 // max acceleration (slew)
);

// angular motion controller
// Measured 2026-08-08 (90 deg turns: ~0.4s settle, <1.4 deg overshoot,
// ~0.25 deg residual). This bot stalls short of the target when overdamped —
// don't raise kD without re-measuring.
lemlib::ControllerSettings angularController(1.09, // kP
                                             0, // kI
                                             4, // kD
                                             5, // anti windup
                                             1, // small error range, deg
                                             100, // small error timeout, ms
                                             3, // large error range, deg
                                             200, // large error timeout, ms
                                             20 // max acceleration (slew)
);

// heading hold while driving straight
lemlib::ControllerSettings headingController(1, // kP
                                             0, // kI
                                             30, // kD
                                             0, // anti windup
                                             1, // small error range, deg
                                             100, // small error timeout, ms
                                             2, // large error range, deg
                                             500, // large error timeout, ms
                                             0 // max acceleration (slew)
);

// alternate lateral values (pidSelector = 1 in motion params)
lemlib::ControllerSettings linearControllerCurve(4, 0, 4, 0, 1, 100, 3, 300, 15);

// short turns (pidSelector = 1)
lemlib::ControllerSettings angularControllerShort(2.07, 0, 11, 0, 2, 200, 4, 250, 20);

// ~135 degree turns (pidSelector = 2)
lemlib::ControllerSettings angularController135(1.69, 0, 11, 0, 2, 200, 4, 250, 20);

// ~180 degree turns (pidSelector = 3)
lemlib::ControllerSettings angularController180(1.59, 0, 11, 0, 2, 200, 4, 250, 20);

// heading hold for the alternate lateral controller
lemlib::ControllerSettings headingControllerCurve(3, 0, 30, 0, 1, 100, 2, 500, 0);

// with pods: vertical + horizontal tracking wheels
// without:   left/right 11W motor-encoder wheels, no horizontal tracking
lemlib::OdomSensors sensors(cfg::PODS_INSTALLED ? &vertical : &motorTrackLeft,
                            cfg::PODS_INSTALLED ? nullptr : &motorTrackRight,
                            cfg::PODS_INSTALLED ? &horizontal : nullptr,
                            nullptr, // second horizontal: never
                            &imu,
                            &distanceLeft, &distanceRight, &distanceFront, &distanceBack);

// driver input curves (deadband / min output / expo gain)
lemlib::ExpoDriveCurve throttleCurve(10, 10, 1.019);
lemlib::ExpoDriveCurve steerCurve(10, 10, 1.019);

lemlib::Chassis chassis(drivetrain, linearController, angularController, headingController,
                        linearControllerCurve, angularControllerShort, angularController135,
                        angularController180, headingControllerCurve, sensors, &throttleCurve,
                        &steerCurve);

DistanceOdom distanceOdom(&imu, &leftTracking, &rightTracking, kDistanceSensors);

// ===========================================================================
// Competition callbacks
// ===========================================================================

void initialize() {
    chassis.calibrate(); // blocks while the IMU calibrates (rumbles "." when done)
    distanceOdom.start();
    distanceOdom.syncToPods();
    lift::start(); // zeroes the cascade — lift must be fully down at power-on
    ui::start(); // SELECT / PREMATCH / MOTORS / COMPARE tabs
}

void disabled() {}

void competitionInitialize() { ui::setTab(ui::TAB_SELECT); }

void autonomous() {
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    cascade.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD); // hold lift position during auton
    ui::setTab(ui::TAB_COMPARE); // watch both estimators + resets live

    // refuse to run a pod-based auton with a dead pod — the pose would be garbage
    if (cfg::PODS_INSTALLED && (!verticalEnc.is_installed() || !horizontalEnc.is_installed())) {
        controller.rumble("---");
        return;
    }

    runRoutine(ui::selectedAutonIndex());
}

void opcontrol() {
    lift::release(); // auton presets off — the driver owns the cascade now
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    cascade.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD); // lift holds position even in driver control
    ui::setTab(ui::TAB_COMPARE);

    while (true) {
        // a SELECT-tab RUN routine owns the drivetrain — don't fight it
        if (ui::testAutonActive()) {
            pros::delay(50);
            continue;
        }

        // drive — joystick layout selected by cfg::DRIVE_SCHEME (config.hpp)
        if (cfg::DRIVE_SCHEME == cfg::DriveScheme::TANK) {
            chassis.tank(controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y),
                         controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y));
        } else {
            int throttle = 0, steer = 0;
            switch (cfg::DRIVE_SCHEME) {
                case cfg::DriveScheme::ARCADE_LEFT: // single stick, left
                    throttle = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
                    steer = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
                    break;
                case cfg::DriveScheme::ARCADE_RIGHT: // single stick, right
                    throttle = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
                    steer = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
                    break;
                default: // SPLIT_ARCADE
                    throttle = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
                    steer = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
                    break;
            }
            if (std::abs(throttle) < cfg::JOYSTICK_DEADBAND) throttle = 0;
            chassis.arcade(throttle, steer);
        }

        // intake — R1 in, R2 out, released = stop
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
            intake.move(127);
            klaw.move(127);
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
            intake.move(-127);
            klaw.move(-127);
        } else {
            intake.move(0);
        }

        // cascade lift — L1 up, L2 down, released = stop
        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
            cascade.move(127);
        } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
            cascade.move(-127);
        } else {
            cascade.move(0);
        }

        // comparison-tool shortcuts
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) ui::takeSnapshot();
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y))
            distanceOdom.resetStats();
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
            distanceOdom.syncToPods();
            distanceOdom.resetStats();
        }

        // (controller screen is owned by the UI task — see controllerUiTick)
        pros::delay(10);
    }
}