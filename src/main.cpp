#include "main.h"

#include <vector>
#include <array>
#include <atomic>
#include <cmath>
#include <memory>
#include "subsystems/cascade.hpp"
#include "subsystems/cascade_config.hpp"
#include "subsystems/claw.hpp"
#include "subsystems/ratchet_claw.hpp"
#include "robot/navigation_gate.hpp"

#include "robot/config.hpp"
#include "robot/driver_controls.hpp"
#include "robot/distance_odom.hpp"
#include "robot/screen_ui.hpp"
#include "robot/motion_runner.hpp"
#include "robot/motion_config.hpp"

static_assert(cfg::DRIVE_SCHEME == cfg::DriveScheme::SPLIT_ARCADE,
              "This hardware milestone preserves split arcade only");

// ===========================================================================
// Devices — every port and dimension comes from robot/config.hpp
// ===========================================================================

pros::Controller controller(pros::E_CONTROLLER_MASTER);
robot::subsystems::Claw manualClaw({.enabled = cfg::PNEUMATIC_CLAW_ENABLED});
robot::subsystems::RatchetClaw ratchetClaw;
robot::subsystems::TogglePistons togglePistons;
static_assert(robot::subsystems::TogglePistonsConfig{}.port != robot::subsystems::ClawConfig{}.port,
              "Toggle and claw valves must use separate three-wire ports");
static_assert(cascade_bringup::bottomSwitchPort != robot::subsystems::TogglePistonsConfig{}.port &&
              (!cfg::PNEUMATIC_CLAW_ENABLED ||
               cascade_bringup::bottomSwitchPort != robot::subsystems::ClawConfig{}.port),
              "The cascade bottom switch must not share a three-wire output");
static_assert([] {
    for (const auto& sensor : cfg::DISTANCE_SENSORS)
        if (sensor.port && sensor.port == cascade_bringup::toggleOpticalPort) return false;
    return true;
}(), "The toggle optical port must not share a range sensor port");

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
void stopAll() { stopDrive(); cascade_bringup::stop(); ratchetClaw.stop(); }
bool driverEnabled() { return robot::driverEnabled(); }
void driverAlignmentTick(bool enteringDriver = false) {
    static setup_alignment::Reference reference;
    static setup_recorder::Aligner aligner;
    if (enteringDriver) aligner = setup_recorder::Aligner{}; // Disabled time cannot satisfy the stable hold.
    const bool healthy = cfg::PODS_INSTALLED && robot::odometryReady();
    if (reference.shouldCapture(healthy)) {
        chassis.setPose(setup_recorder::referenceX, setup_recorder::referenceY, setup_recorder::referenceHeading);
        distanceOdom.syncToPods();
        reference.captured();
    }
    setup_recorder::Snapshot sample;
    sample.timestampMs = pros::millis();
    sample.poseValid = reference.valid(healthy);
    const auto pose = chassis.getPose();
    sample.x = pose.x; sample.y = pose.y; sample.heading = pose.theta;
    // The R5 readiness check consumes only FRONT; other range sensors cannot block green.
    if (auto* front = kDistanceSensors[cfg::DS_FRONT]) {
        auto& range = sample.ranges[0];
        range.connected = front->is_installed();
        if (range.connected) {
            range.mm = front->get_distance();
            range.valid = range.mm >= 20 && range.mm <= 2000;
        }
    }
    ui::updateAlignment(aligner.update(sample), sample.poseValid, reference.lost());
}
std::atomic<bool> testAuton {false}; // SELECT-tab RUN or driver-skills route in progress
std::atomic<bool> fieldAutonRan {false}; // a field autonomous period happened this power cycle
std::atomic<int> testAutonIndex {-1}; // -1 = the selected routine (RUN button)
void runAutonomousRoutine(int index) {
    const bool liftTest = index >= 0 && index < AUTON_COUNT && AUTON_LIST[index].fieldOnlyLiftTest;
    if (liftTest && !robot::fieldAutonomousEnabled()) return;
    ratchetClaw.stop();
    if (!robot::autonomousEnabled()) return;
    if (!liftTest) {
        manualClaw.beginAutonomousControl(); // Permit route commands; do not move the piston here.
        togglePistons.deploy(); // Release air; bands lower both toggles before the route.
    }
    cancelRoutine();
    stopAll();
    runRoutine(index); // only this autonomous path dispatches a route
    if (robot::autonomousEnabled()) {
        chassis.cancelAllMotions();
        stopAll();
    }
}
void testAutonTask(void*) {
    pros::delay(30); // let the driver loop notice and release its outputs
    const int index = testAutonIndex.load();
    runAutonomousRoutine(index < 0 ? ui::selectedAutonIndex() : index); // exactly what the field would call
    testAuton.store(false);
}
}
bool robot::autonomousEnabled() {
    return testAuton.load() || (pros::competition::is_autonomous() && !pros::competition::is_disabled());
}
bool robot::fieldAutonomousEnabled() {
    return !testAuton.load() && pros::competition::is_autonomous() && !pros::competition::is_disabled();
}
bool robot::driverEnabled() {
    return !testAuton.load() && !pros::competition::is_disabled() && !pros::competition::is_autonomous();
}
bool robot::testAutonActive() { return testAuton.load(); }
bool robot::startTestAuton() {
    const int selected = ui::selectedAutonIndex();
    if (selected < 0 || selected >= AUTON_COUNT || AUTON_LIST[selected].fieldOnlyLiftTest) return false;
    if (DRIVER_SETUP_ALIGNMENT || !cfg::SCREEN_RUN_ENABLED || pros::competition::is_connected() || testAuton.exchange(true)) return false;
    testAutonIndex.store(-1);
    pros::c::task_create(testAutonTask, nullptr, TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "test-auton");
    return true;
}
bool robot::startDriverSkillsAuton() {
    const int index = autonIndexByName(DRIVER_SKILLS_AUTON);
    if (AUTON_LIST[index].fieldOnlyLiftTest) return false;
    if (DRIVER_SKILLS_AUTON[0] == '\0' || fieldAutonRan.load() || testAuton.exchange(true)) return false;
    testAutonIndex.store(index);
    pros::c::task_create(testAutonTask, nullptr, TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT, "skills-auton");
    return true;
}
void robot::stopTestAuton() { testAuton.store(false); }
pros::Distance* robot::distanceSensor(int id) {
    return id >= 0 && id < cfg::DS_COUNT ? kDistanceSensors[id] : nullptr;
}
bool robot::odometryReady() {
    return odometryStarted.load() && robot::odometryInputsConfigured() &&
        imu.is_installed() && !imu.is_calibrating() && std::isfinite(imu.get_rotation()) &&
        imu.get_rotation() != PROS_ERR_F &&
        (!cfg::PODS_INSTALLED || (verticalEnc.is_installed() && horizontalEnc.is_installed() &&
            verticalEnc.get_position() != PROS_ERR && horizontalEnc.get_position() != PROS_ERR));
}
namespace { std::atomic<bool> calibrationRun {false}; }
pod_spin::Sample robot::podSample() {
    pod_spin::Sample s;
    const double rotation = imu.get_rotation();
    s.valid = cfg::PODS_INSTALLED && robot::odometryReady() && std::isfinite(rotation);
    if (!s.valid) return s;
    s.verticalIn = vertical.getDistanceTraveled(); // same calls, signs and scale as lemlib::update()
    s.horizontalIn = horizontal.getDistanceTraveled();
    s.headingDeg = float(rotation * cfg::IMU_SCALE);
    return s;
}
void robot::setCalibrationRun(bool active) { calibrationRun.store(active); }
bool robot::navigationReady() {
    // Validated geometry, or a calibration benchmark running on provisional
    // odometry: that benchmark is how the geometry gets validated.
    return robot::odometryReady() &&
        (robot::odometryConfigured() || (calibrationRun.load() && robot::odometryCalibrationConfigured()));
}

// ===========================================================================
// Team PID configuration retained as starting settings. Historical measurement
// comments below describe the team's earlier drivetrain, not this rebuilt robot.
// ===========================================================================

lemlib::Drivetrain drivetrain(&leftMotors, &rightMotors, cfg::TRACK_WIDTH,
                              cfg::DRIVE_WHEEL_DIAMETER, cfg::DRIVE_WHEEL_RPM,
                              cfg::HORIZONTAL_DRIFT);

lemlib::ControllerSettings settings(motion_config::Gains g) {
    return {g.p, g.i, g.d, g.windup, g.smallError, float(g.smallMs), g.largeError, float(g.largeMs), g.slew};
}
const auto linearController = settings(motion_config::linear);
const auto angularController = settings(motion_config::angular);
const auto headingController = settings(motion_config::heading);
const auto linearControllerCurve = settings(motion_config::linearCurve);
const auto angularControllerShort = settings(motion_config::angularShort);
const auto angularController135 = settings(motion_config::angular135);
const auto angularController180 = settings(motion_config::angular180);
const auto headingControllerCurve = settings(motion_config::headingCurve);

// with pods: vertical + horizontal tracking wheels
// without:   left/right 11W motor-encoder wheels, no horizontal tracking
lemlib::OdomSensors sensors(cfg::PODS_INSTALLED ? &vertical : &motorTrackLeft,
                            cfg::PODS_INSTALLED ? nullptr : &motorTrackRight,
                            cfg::PODS_INSTALLED ? &horizontal : nullptr,
                            nullptr, // second horizontal: never
                            &imu,
                            nullptr, nullptr, nullptr, nullptr);

// driver input curves (deadband / min output / expo gain)
lemlib::ExpoDriveCurve throttleCurve(drive_bringup::curveDeadband, drive_bringup::curveMinOutput,
                                    drive_bringup::curveGain);
lemlib::ExpoDriveCurve steerCurve(drive_bringup::curveDeadband, drive_bringup::curveMinOutput,
                                 drive_bringup::curveGain);

lemlib::Chassis chassis(drivetrain, linearController, angularController, headingController,
                        linearControllerCurve, angularControllerShort, angularController135,
                        angularController180, headingControllerCurve, sensors, &throttleCurve,
                        &steerCurve);

DistanceOdom distanceOdom(&imu, &leftTracking, &rightTracking, kDistanceSensors);

// ===========================================================================
// Competition callbacks
// ===========================================================================

void initialize() {
    togglePistons.initialize(); // UP before IMU calibration; both pistons share G.
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    cascade_bringup::initialize();
    manualClaw.initialize(); // Old pneumatic H output remains disabled.
    ratchetClaw.initialize(); // P3 starts stopped; intake and release are driver only.
    stopAll();
    if ((robot::odometryConfigured() || robot::odometryCalibrationConfigured()) && imu.is_installed() &&
        (!cfg::PODS_INSTALLED || (verticalEnc.is_installed() && horizontalEnc.is_installed()))) {
        chassis.calibrate();
        odometryStarted.store(!imu.is_calibrating() && std::isfinite(imu.get_rotation()));
        if (robot::navigationReady()) {
            distanceOdom.start();
            distanceOdom.syncToPods();
        }
    }
    ui::start();
    motiontest::initialize();
    ui::setTab(ui::TAB_CASCADE);
    // Initialization only configures devices and starts read-only odometry/UI.
}
void disabled() {
    ratchetClaw.stop();
    motiontest::cancel();
    cancelRoutine();
    stopAll();
    chassis.cancelAllMotions();
    stopAll();
    // free the drive so the robot can be pushed into position (ZERO + jig)
    // and moved off the field after a match, whatever a motion left behind
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
}
void competition_initialize() {
    togglePistons.raise(); // UP for pre-match setup, independent of the last driver state.
    stopAll();
    ui::setTab(ui::TAB_SELECT);
}
void autonomous() {
    ratchetClaw.stop();
    if (!robot::autonomousEnabled()) return;
    if (!testAuton.load()) fieldAutonRan.store(true); // a real match: driver skills auto-start stays off
    runAutonomousRoutine(ui::selectedAutonIndex());
}
void opcontrol() {
  // Driver skills (robot/competition.hpp): under a field with no autonomous
  // period yet, run the route first; A hands control to the driver. Without a
  // field, X starts it. Once per power cycle.
  static bool skillsAutonUsed = false;
  if (!skillsAutonUsed && DRIVER_SKILLS_AUTON[0] != '\0' && pros::competition::is_connected()) {
      skillsAutonUsed = true;
      robot::startDriverSkillsAuton();
  }
  while (true) {
    cancelRoutine();
    stopAll();
    chassis.cancelAllMotions(); // no previous autonomous motion may own driver outputs
    const bool motionIdle = motiontest::prepareDriver();
    if constexpr (DRIVER_SETUP_ALIGNMENT) {
        driverAlignmentTick(true);
        ui::setTab(ui::TAB_ALIGN);
    }
    ratchetClaw.beginDriverControl(controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1) == 1,
        controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2) == 1);
    driver_controls::HomeButton home;
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    std::uint32_t wake = pros::millis();
    while (driverEnabled()) {
        // R1 intake and R2 release are independent of cascade and drivetrain handoff.
        // This PROS build returns raw VEX status: 1 = tethered, 2 = radio.
        // Accept both, but not offline (0) or PROS_ERR from a failed read.
        const int controllerLink = controller.is_connected();
        const bool controllerOnline = controllerLink == 1 || controllerLink == 2;
        ratchetClaw.updateDriverInput(driverEnabled() && controllerOnline,
            controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1) == 1,
            controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2) == 1);
        const int homeButton = controller.get_digital(pros::E_CONTROLLER_DIGITAL_B);
        const bool homePressed = home.update(controllerOnline, homeButton);
        if (!motionIdle) {
            // Drivetrain handoff does not block the independent claw controls.
            pros::Task::delay_until(&wake, drive_bringup::updateMs);
            continue;
        }
        if (!skillsAutonUsed && DRIVER_SKILLS_AUTON[0] != '\0' &&
            controller.get_digital(pros::E_CONTROLLER_DIGITAL_X) == 1) { // practice: X starts the skills route
            skillsAutonUsed = true;
            robot::startDriverSkillsAuton();
        }
        if (!driverEnabled()) break;
        if constexpr (DRIVER_SETUP_ALIGNMENT) {
            motiontest::driverArcade(0, 0); // Push the robot by hand; no joystick movement.
            driverAlignmentTick();
        } else {
            const int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
            const int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
            const auto [throttle, steer] = driver_controls::drive(leftY, rightX);
            motiontest::driverArcade(throttle, steer); // same LemLib response; serialized ownership
        }
        const int l1 = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1);
        const int l2 = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2);
        const auto lift = driver_controls::lift(driverEnabled() && controllerOnline, l1, l2);
        cascade_bringup::updateDriverInputs(lift, homePressed);
        // No intake/wrist devices, old macros or diagnostic hotkeys.
        pros::Task::delay_until(&wake, drive_bringup::updateMs);
    }
    stopAll();
    // A SELECT-tab RUN or the driver-skills route is in progress: wait for it,
    // A cancels it, and either way the robot goes straight back to the driver.
    if (robot::testAutonActive()) {
        while (robot::testAutonActive()) {
            if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_A) == 1) robot::stopTestAuton();
            pros::delay(20);
        }
        continue;
    }
    // Under a field, a mode change ends this task on its own.
    if (pros::competition::is_connected() || !motionIdle) return;
  }
}
