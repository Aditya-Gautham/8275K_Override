#include "main.h"

#include <vector>
#include <array>
#include <atomic>
#include <cmath>
#include <memory>
#include "subsystems/cascade.hpp"
#include "subsystems/claw.hpp"
#include "robot/navigation_gate.hpp"

#include "robot/config.hpp"
#include "robot/distance_odom.hpp"
#include "robot/screen_ui.hpp"

static_assert(cfg::DRIVE_SCHEME == cfg::DriveScheme::SPLIT_ARCADE,
              "This hardware milestone preserves split arcade only");

// ===========================================================================
// Devices — every port and dimension comes from robot/config.hpp
// ===========================================================================

pros::Controller controller(pros::E_CONTROLLER_MASTER);
robot::subsystems::Claw manualClaw;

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
// Only configured range ports get devices; port 0 never initializes hardware.
namespace {
std::array<std::unique_ptr<pros::Distance>, cfg::DS_COUNT> makeRangeDevices() {
    std::array<std::unique_ptr<pros::Distance>, cfg::DS_COUNT> devices;
    for (int i = 0; i < cfg::DS_COUNT; ++i)
        if (cfg::DISTANCE_SENSORS[i].port > 0)
            devices[i] = std::make_unique<pros::Distance>(cfg::DISTANCE_SENSORS[i].port);
    return devices;
}
auto rangeDevices = makeRangeDevices();
pros::Distance* kDistanceSensors[cfg::DS_COUNT] {
    rangeDevices[0].get(), rangeDevices[1].get(), rangeDevices[2].get(), rangeDevices[3].get()};
std::atomic<bool> odometryStarted {false};
void stopDrive() { chassis.setDrive(0, 0); }
void stopAll() { stopDrive(); cascade_bringup::stop(); }
bool driverEnabled() {
    return !pros::competition::is_disabled() && !pros::competition::is_autonomous();
}
}
pros::Distance* robot::distanceSensor(int id) {
    return id >= 0 && id < cfg::DS_COUNT ? kDistanceSensors[id] : nullptr;
}
bool robot::navigationReady() {
    return odometryStarted.load() && robot::odometryConfigured() &&
        imu.is_installed() && !imu.is_calibrating() && std::isfinite(imu.get_rotation()) &&
        (!cfg::PODS_INSTALLED || (verticalEnc.is_installed() && horizontalEnc.is_installed()));
}

// ===========================================================================
// Team PID configuration retained as starting settings. Historical measurement
// comments below describe the team's earlier drivetrain, not this rebuilt robot.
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
                            nullptr, nullptr, nullptr, nullptr);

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
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    cascade_bringup::initialize();
    manualClaw.initialize(); // H extended/open once at program startup
    stopAll();
    if (robot::odometryConfigured() && imu.is_installed() &&
        (!cfg::PODS_INSTALLED || (verticalEnc.is_installed() && horizontalEnc.is_installed()))) {
        chassis.calibrate();
        odometryStarted.store(!imu.is_calibrating() && std::isfinite(imu.get_rotation()));
        if (robot::navigationReady()) {
            distanceOdom.start();
            distanceOdom.syncToPods();
        }
    }
    ui::start();
    ui::setTab(ui::TAB_CASCADE);
}
void disabled() {
    stopAll();
    chassis.cancelAllMotions();
    stopAll();
}
void competition_initialize() { stopAll(); ui::setTab(ui::TAB_SELECT); }
void autonomous() {
    stopAll();
    ui::setTab(ui::TAB_COMPARE);
    runRoutine(ui::selectedAutonIndex()); // safe default None; navigation-gated
    chassis.cancelAllMotions();
    stopAll();
}
void opcontrol() {
    stopAll();
    manualClaw.beginDriverControl(controller.get_digital(pros::E_CONTROLLER_DIGITAL_B) == 1);
    bool yWasHeld = controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y) == 1;
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    std::uint32_t wake = pros::millis();
    while (driverEnabled()) {
        const bool yHeld = controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y) == 1;
        const bool yPressed = yHeld && !yWasHeld;
        yWasHeld = yHeld; // ignored/held presses are never queued
        const bool homeWasActive = cascade_bringup::status().returnHome.active();
        // Consume B edges during Y, without allowing the claw to close in transit.
        manualClaw.updateDriverInput(driverEnabled() && !homeWasActive && !yPressed,
            controller.get_digital(pros::E_CONTROLLER_DIGITAL_B) == 1);
        // A selected diagnostic owns the drive while running.
        if (ui::testAutonActive()) {
            cascade_bringup::stop();
            pros::Task::delay_until(&wake, drive_bringup::updateMs);
            continue;
        }
        int throttle = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        const int steer = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
        if (std::abs(throttle) < cfg::JOYSTICK_DEADBAND) throttle = 0;
        if (!driverEnabled()) break;
        chassis.arcade(throttle, steer); // same split sticks, curves and full output
        const bool liftUp = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1) == 1;
        const bool liftDown = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2) == 1;
        // Open before issuing macro lift voltage; no piston-arrival feedback exists.
        if (!liftUp && !liftDown && (yPressed || homeWasActive) &&
            manualClaw.position() != robot::subsystems::ClawPosition::Open)
            manualClaw.open();
        cascade_bringup::updateDriverInputs({driverEnabled(), liftUp, liftDown}, yPressed);
        // No intake/wrist devices, old macros or diagnostic hotkeys.
        pros::Task::delay_until(&wake, drive_bringup::updateMs);
    }
    stopAll();
}
