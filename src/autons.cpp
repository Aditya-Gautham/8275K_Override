#include "autons.h"

#include <cmath>
#include <cstdio>
#include <atomic>

#include "main.h"
#include "pros/rtos.hpp"
#include "robot/distance_odom.hpp"
#include "subsystems/cascade.hpp"
#include "subsystems/claw.hpp"
#include "robot/screen_ui.hpp"
#include "robot/telemetry.hpp"
#include "robot/motion_runner.hpp"
#include "robot/auton_geometry.hpp"
#include "robot/wall_localizer.hpp"
#include "lemlib/chassis/odom.hpp"

namespace {
std::atomic<bool> routeActive {false}, routeFault {false};
// Preserve route delays while allowing the autonomous worker to stop promptly.
bool waitAuton(unsigned durationMs) {
    const auto start = pros::millis();
    while (pros::millis() - start < durationMs) {
        if (!motiontest::allowed()) return false;
        const auto remaining = durationMs - (pros::millis() - start);
        pros::delay(remaining < 10 ? remaining : 10);
    }
    return motiontest::allowed();
}
bool routeReady() {
    return !routeFault.load() &&
        robot::navigationReady() &&
        pros::competition::is_autonomous() && !pros::competition::is_disabled();
}
}

/**
 * Override quick reference (Game Manual v1.1 — see robot/field.hpp for the
 * full cheat-sheet):
 *   - 15 s autonomous. Don't touch anything across the Autonomous Line (SG7).
 *   - AWP (SC8): >=7 Pins scored on your side, >=3 Goals with >=2 of your
 *     Pins, and NEITHER robot contacting the Field Perimeter at 0:00.
 *     Criteria get harder in the Sept 3 manual update for Worlds-qualifying
 *     events — re-check before signature events.
 *   - Autonomous Bonus: 12 (6/6 on a tie). Alliance Pin: 5. Yellow Pin: 10.
 *
 * These are SKELETONS: the drivetrain exists but the Override mechanisms
 * don't yet. Every routine starts from a wall-referenced pose and shows the
 * intended reset pattern so routes can be dropped in as the robot grows.
 *
 * Coordinates: center origin, +X east, +Y north, heading 0 = north (CW+).
 * Set the start pose by measuring the robot's tracking center on the tiles.
 */

// ---------------------------------------------------------------------------
// match autons
// ---------------------------------------------------------------------------

void elims() {
    if (!motiontest::allowed()) return; // Enabled autonomous worker only.
    ui::clearAutonPoseReport();
    chassis.setPose(-6.375, -14.5, 180);
    cascade_bringup::startMoveToHeight(11.5); // raise preload while driving
    chassis.moveToPoint(-6, -10, 1000, {.forwards = false, .minSpeed = 40, .earlyExitRange = 2});
    // backward to the first goal, score preload
    chassis.turnToPoint(-20, -2, 500, {.forwards = false, .minSpeed = 10, .earlyExitRange = 3});
    chassis.moveToPoint(-20, -2, 650, {.forwards = false, .minSpeed = 40, .earlyExitRange = 2});
    cascade_bringup::stop();
    cascade_bringup::startMoveToHeight(6);
    if (!waitAuton(300)) return;
    if (!motiontest::allowed()) return;
    manualClaw.open();
    if (!waitAuton(150)) return; // score preload
    // move away, lower for the first pin-cone pickup
    chassis.moveToPoint(-12, -7, 1000, {.minSpeed = 30, .earlyExitRange = 2});
    cascade_bringup::stop();
    cascade_bringup::startMoveToHeight(3.5);
    // backward to the first pin cone combo, swing onto it, grab
    chassis.turnToPoint(-19, -11, 500, {.forwards = false, .minSpeed = 10, .earlyExitRange = 3});
    chassis.moveToPoint(-19, -11, 1000, {.forwards = false, .minSpeed = 25, .earlyExitRange = 2});
    chassis.swingToHeading(0, DriveSide::RIGHT, 650, {.minSpeed = 80});
    if (!waitAuton(300)) return;
    if (!motiontest::allowed()) return;
    manualClaw.close(); // grab the combo
    if (!waitAuton(150)) return;
    cascade_bringup::stop();
    cascade_bringup::startMoveToHeight(18);
    chassis.moveToPoint(-12.5, -8.5, 1500, {.minSpeed = 30, .earlyExitRange = 3, .pidSelector = 1});
    // backward to the first goal again, score the combo
    chassis.turnToPoint(-20, -2, 1500, {.forwards = false, .minSpeed = 10, .earlyExitRange = 3, .pidSelector = 1});
    chassis.moveToPoint(-20, -2, 650, {.forwards = false, .minSpeed = 40, .earlyExitRange = 2});
    cascade_bringup::stop();
    cascade_bringup::startMoveToHeight(8);
    if (!waitAuton(500)) return;
    if (!motiontest::allowed()) return;
    manualClaw.open(); // score the combo
    if (!waitAuton(150)) return;
    cascade_bringup::stop();
    // cross to the other side, lower for the second pickup
    chassis.moveToPoint(8, -7, 1500, {.minSpeed = 15, .earlyExitRange = 2, .pidSelector = 1});
    cascade_bringup::startMoveToHeight(3.5);
    // backward to the second pin cone combo, swing onto it, grab
    chassis.turnToPoint(14, -11, 500, {.forwards = false, .minSpeed = 10, .earlyExitRange = 3, .pidSelector = 3});
    chassis.moveToPoint(14, -11, 1400, {.forwards = false, .minSpeed = 25, .earlyExitRange = 2});
    chassis.swingToHeading(0, DriveSide::LEFT, 650, {.minSpeed = 80});
    if (!waitAuton(350)) return;
    if (!motiontest::allowed()) return;
    manualClaw.close(); // grab the combo
    cascade_bringup::stop();
    if (!waitAuton(100)) return;
    cascade_bringup::startMoveToHeight(22); // raise for the goal
    chassis.moveToPoint(12.5, -8.5, 1000, {.minSpeed = 30, .earlyExitRange = 2, .pidSelector = 1});
    // backward to the second goal, score the combo
    chassis.turnToPoint(20, -2, 500, {.forwards = false, .minSpeed = 10, .earlyExitRange = 3});
    chassis.moveToPoint(20, -2, 600, {.forwards = false, .minSpeed = 40, .earlyExitRange = 2});
    cascade_bringup::stop();
    cascade_bringup::startMoveToHeight(12);
    if (!waitAuton(450)) return;
    if (!motiontest::allowed()) return;
    manualClaw.open(); // score the combo
    if (!waitAuton(150)) return;
    cascade_bringup::stop();
    chassis.moveToPoint(-24, -12, 2000, {.minSpeed = 100, .earlyExitRange = 4, .pidSelector = 1});
    /*
    chassis.moveToPoint(-12, -7, 1500, {.minSpeed = 40, .earlyExitRange = 2});
    cascade_bringup::startMoveToHeight(3.5);
    chassis.moveToPoint(20, 20, 1500, {.forwards = false, .minSpeed = 15, .earlyExitRange = 2, .pidSelector = 1});
    chassis.waitUntilDone();
    if (!motiontest::allowed()) return;
    manualClaw.close();
    */
    
    
    

    
/*
chassis.moveToPoint(-13.5, -13.5, 600,
        {.forwards = false, .minSpeed = 40, .earlyExitRange = 2});
    chassis.turnToHeading(90, 500, {.minSpeed = 40, .pidSelector = 1});
    chassis.moveToPoint(-48, -13.5, 1500,
        {.forwards = false, .minSpeed = 127, .earlyExitRange = 2});
*/
    
    
    

    /*
    ui::clearAutonPoseReport();
    // set seed position
    chassis.setPose(-6.75, -63.75, 180);
    // ---------------------------------------------------------------------------
    // PRELOAD SCORE SEQUENCE (SUBJECT TO CHANGE)
    // ---------------------------------------------------------------------------
    cascade_bringup::startMoveToHeight(11.0); // Lift and reverse together; lift faults are report-only.
    // Drive backwards to clear and hit toggle.
    chassis.moveToPoint(-6.75, -60, 1000, {.forwards = false, .minSpeed = 30});
    // Turn towards alliance goal
    chassis.turnToHeading(145, 400, {.minSpeed = 60, .pidSelector = 0});
    // Move to goal
    chassis.moveToPoint(-18.5, -51.5, 1000, {.forwards = false, .minSpeed = 45});
    pros::delay(250); // Wait 500 ms
    manualClaw.open(); // Open claw to score preload
    pros::delay(500); // Wait 500 ms
    
    // CAN BE MOTION CHAINED
    // move away from alliance goal
    chassis.moveToPoint(-8, -48, 1000, {.forwards = true, .minSpeed = 45});
    cascade_bringup::stop(); // Replace any still-running raise request.
    cascade_bringup::startMoveToHeight(5.5); // Lower lift extra to account of string tension


    // turn towards pin cone combo
    chassis.turnToHeading(290, 2000, {.minSpeed = 30, .pidSelector = 3});
    // drive to the pin cone combo (must be accurate)
    chassis.moveToPoint(13.5, -58.5, 1500, {.forwards = false, .maxSpeed = 127});
    // VITAL DO NOT MOTION CHAIN
    // swing for pin cone combo
    chassis.swingToHeading(180, lemlib::DriveSide::LEFT, 1250, {.direction = lemlib::AngularDirection::CW_CLOCKWISE, .maxSpeed = 70, .minSpeed = 60,}, false);
    // grab the pin cone combo
    manualClaw.close();
    cascade_bringup::startMoveToHeight(22.0); // raise cascade
    // Left locked; right moves
    chassis.swingToHeading(-50, lemlib::DriveSide::LEFT, 1000, {.direction = lemlib::AngularDirection::CCW_COUNTERCLOCKWISE, .maxSpeed = 127, .minSpeed = 60}, false);
    chassis.swingToHeading(270, lemlib::DriveSide::RIGHT, 1000, {.direction = lemlib::AngularDirection::CCW_COUNTERCLOCKWISE, .maxSpeed = 127, .minSpeed = 50}, false);
    // CAN BE MOTION CHAINED
    // move backwards to midpoint
    chassis.moveToPoint(12, -60, 1000, {.forwards = true, .maxSpeed = 127});
    // turn to neutral goal 
    chassis.turnToHeading(225, 1000, {.minSpeed = 30, .pidSelector = 3});
    // drive to neutral goal
    chassis.moveToPoint(21.5, -48.5, 1500, {.forwards = false, .maxSpeed = 127});
    pros::delay(250); // Wait 500 ms
    manualClaw.open(); // Open claw to score pin cone combo
    pros::delay(500); // Wait 500 ms
    cascade_bringup::stop(); // Replace any still-running raise request.
    chassis.moveToPoint(8, -48, 1000, {.forwards = true, .minSpeed = 45});
    cascade_bringup::stop(); // Replace any still-running raise request.
    cascade_bringup::startMoveToHeight(5.5); // Lower lift extra to account of string tension

     // turn towards pin cone combo
    chassis.turnToHeading(70, 2000, {.minSpeed = 30, .pidSelector = 3});
    // drive to the pin cone combo (must be accurate)
    chassis.moveToPoint(-13.5, -58.5, 1500, {.forwards = false, .maxSpeed = 127});
    // VITAL DO NOT MOTION CHAIN
    // swing for pin cone combo
    chassis.swingToHeading(180, lemlib::DriveSide::RIGHT, 1250, {.direction = lemlib::AngularDirection::CCW_COUNTERCLOCKWISE, .maxSpeed = 70, .minSpeed = 60,}, false);
    // grab the pin cone combo
    manualClaw.close();
    cascade_bringup::startMoveToHeight(18.0); // raise cascade
    // Left locked; right moves
    chassis.swingToHeading(50, lemlib::DriveSide::RIGHT, 1000, {.direction = lemlib::AngularDirection::CW_CLOCKWISE, .maxSpeed = 127, .minSpeed = 60}, false);
    chassis.swingToHeading(90, lemlib::DriveSide::LEFT, 1000, {.direction = lemlib::AngularDirection::CW_CLOCKWISE, .maxSpeed = 127, .minSpeed = 50}, false);
    // CAN BE MOTION CHAINED
    // move backwards to midpoint
    chassis.moveToPoint(-12, -60, 1000, {.forwards = true, .maxSpeed = 127});
    // turn to neutral goal 
    chassis.turnToHeading(135, 1000, {.minSpeed = 30, .pidSelector = 3});
    // drive to neutral goal
    chassis.moveToPoint(-21.5, -48.5, 1500, {.forwards = false, .maxSpeed = 127});
    pros::delay(250); // Wait 500 ms
    manualClaw.open(); // Open claw to score pin cone combo
    pros::delay(500); // Wait 500 ms
    cascade_bringup::stop(); // Replace any still-running raise request.
   
    */
    

    // report final pose 
    const auto finalPose = chassis.getPose();
    ui::reportAutonPose(finalPose.x, finalPose.y, finalPose.theta);
}

void swingBenchmark() {
    if (!motiontest::allowed()) return;
    ui::clearAutonPoseReport();
    chassis.setPose(0, 0, 90); // Repeatable 120-degree swing to 180.
    chassis.swingToHeading(180, lemlib::DriveSide::RIGHT, 1500, {.direction = lemlib::AngularDirection::CW_CLOCKWISE, .maxSpeed = 127}, false);
    const auto finalPose = chassis.getPose();
    ui::reportAutonPose(finalPose.x, finalPose.y, finalPose.theta);
}

void soloAWP() {
    // The operator pasted b579803's AWP into Elims; share that exact route
    // rather than maintaining a second copy with different tuning.
    elims();
}

void leftQual() {
    if (!routeReady()) return;
    chassis.setPose(0, 0, 0); // TODO(route)
    //distanceOdom.syncToPods();
    chassis.moveToPoint(0, 48, 1500);
}

void rightQual() {
    chassis.setPose(0, 0, 0); // TODO(route)
    distanceOdom.syncToPods();
}

// ---------------------------------------------------------------------------
// skills — 60 s autonomous, GPS strip installed, all goals start empty (RSC4)
// ---------------------------------------------------------------------------

void skills() {
    chassis.setPose(0, 0, 0); // TODO(route): legal start in the red-station quadrant (RSC2a)
    distanceOdom.syncToPods(); 
    // TODO(route): match loads come only through red Loaders (RSC2d)
}

// ---------------------------------------------------------------------------
// test / tuning routines
// ---------------------------------------------------------------------------

void turn135() {
    if (!routeReady()) return;
    motiontest::MotionRequest step{1, "Turn 135 CW", motiontest::Kind::Turn, {0, 0, 135}, 5000};
    step.pidSelector = 2; // Existing angular135 preset.
    step.direction = 1;
    motiontest::runSequence("Turn 135 CW", {0, 0, 0}, &step, 1,
                            motiontest::TimeoutPolicy::Abort);
}

void turn45() {
    if (!routeReady()) return;
    motiontest::MotionRequest step{1, "Turn 45 CW", motiontest::Kind::Turn, {0, 0, 45}, 5000};
    step.pidSelector = 1; // Validate the short-turn preset at 45; no assumed range.
    step.direction = 1;
    motiontest::runSequence("Turn 45 CW", {0, 0, 0}, &step, 1,
                            motiontest::TimeoutPolicy::Abort);
}

void turn180() {
    if (!routeReady()) return;
    motiontest::MotionRequest step{1, "Turn 180 CW", motiontest::Kind::Turn, {0, 0, 180}, 5000};
    step.pidSelector = 3; // Existing angular180 preset; Turn 90 CW stays on selector 0.
    step.direction = 1; // Clockwise; explicitly disambiguates the 180-degree target.
    motiontest::runSequence("Turn 180 CW", {0, 0, 0}, &step, 1,
                            motiontest::TimeoutPolicy::Abort);
}

void turn90() {
    if (!routeReady()) return;
    motiontest::MotionRequest step{1, "Turn 90 CW", motiontest::Kind::Turn, {0, 0, 90}, 5000};
    step.pidSelector = 0; // Existing default angular PID, never selected by angle.
    step.direction = 1; // Clockwise; one quarter turn only.
    motiontest::runSequence("Turn 90 CW", {0, 0, 0}, &step, 1,
                            motiontest::TimeoutPolicy::Abort);
}

void forward48() {
    if (!routeReady()) return;
    // The sequence owns its seed pose. No controller/USB commands can change it.
    const motiontest::MotionRequest steps[]{
        {1, "Forward 48", motiontest::Kind::Point, {0, 48, 0}, 5000}
    };
    motiontest::runSequence("Forward 48", {0, 0, 0}, steps, 1,
                            motiontest::TimeoutPolicy::Continue);
}

/**
 * The pods-vs-distance-sensors experiment. Place the robot anywhere with a
 * known pose (a corner jig is ideal), update setPose below, run, and watch
 * the COMPARE tab: cyan = pods, orange = distance odometry.
 *
 * Drives a 36" square twice — enough turning to accumulate real odom error —
 * then returns to start, where physical truth is easy to measure. The final
 * snapshot freezes both estimates for writing down.
 */
void compareDrive() {
    chassis.setPose(0, -24, 0); // TODO(test): set to the real staged pose
    distanceOdom.syncToPods();
    distanceOdom.resetStats();

    for (int lap = 0; lap < 2; lap++) {
        if (!routeReady()) return;
        chassis.moveToPoint(0, 12, 3000, {.maxSpeed = 80});
        if (!routeReady()) return;
        chassis.turnToHeading(90, 1500);
        if (!routeReady()) return;
        chassis.moveToPoint(36, 12, 3000, {.maxSpeed = 80});
        if (!routeReady()) return;
        chassis.turnToHeading(180, 1500);
        if (!routeReady()) return;
        chassis.moveToPoint(36, -24, 3000, {.maxSpeed = 80});
        if (!routeReady()) return;
        chassis.turnToHeading(270, 1500);
        if (!routeReady()) return;
        chassis.moveToPoint(0, -24, 3000, {.maxSpeed = 80});
        if (!routeReady()) return;
        chassis.turnToHeading(0, 1500);
        chassis.waitUntilDone();
    }
    ui::takeSnapshot(); // freeze final estimates on the COMPARE tab
}

/**
 * Straight-line drive diagnosis — answers "why does it curve?" with numbers.
 * Pushes both sides at equal voltage (open loop: no PID, no odometry, no
 * curves involved) for ~2s, measuring every motor's velocity + current and
 * the IMU heading drift. Results + automated hints land on the MOTORS tab.
 * Run it with ~8 feet of clear space in front of the robot.
 */
void driveDiag() {
    if (!routeReady()) return;
    ui::DriveDiagResult r {};
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);

    chassis.setDrive(6000, 6000); // 50% voltage, both sides identical
    pros::delay(400); // let it spin up before measuring

    const double h1 = imu.get_rotation() * cfg::IMU_SCALE;
    double vl[3] = {0}, vr[3] = {0}, cl[3] = {0}, cr[3] = {0};
    int nl[3] = {0}, nr[3] = {0};
    const int SAMPLES = 30; // 30 x 50ms = 1.5s measurement window
    for (int t = 0; t < SAMPLES; t++) {
        const std::vector<double> lv = leftMotors.get_actual_velocity_all();
        const std::vector<double> rv = rightMotors.get_actual_velocity_all();
        const std::vector<std::int32_t> lc = leftMotors.get_current_draw_all();
        const std::vector<std::int32_t> rc = rightMotors.get_current_draw_all();
        for (int i = 0; i < 3; i++) {
            if (i < (int)lv.size() && std::isfinite(lv[i]) && lc[i] != PROS_ERR) {
                vl[i] += lv[i];
                cl[i] += lc[i];
                nl[i]++;
            }
            if (i < (int)rv.size() && std::isfinite(rv[i]) && rc[i] != PROS_ERR) {
                vr[i] += rv[i];
                cr[i] += rc[i];
                nr[i]++;
            }
        }
        pros::delay(50);
    }
    const double h2 = imu.get_rotation() * cfg::IMU_SCALE;
    chassis.setDrive(0, 0);

    for (int i = 0; i < 3; i++) {
        r.velLeft[i] = nl[i] ? float(vl[i] / nl[i]) : 0;
        r.curLeft[i] = nl[i] ? float(cl[i] / nl[i]) : 0;
        r.velRight[i] = nr[i] ? float(vr[i] / nr[i]) : 0;
        r.curRight[i] = nr[i] ? float(cr[i] / nr[i]) : 0;
    }
    // side averages from the 11W motors only (front + back) — the 5.5W
    // middles report on their own scale and would poison the comparison
    r.avgVelLeft = (r.velLeft[0] + r.velLeft[2]) / 2;
    r.avgVelRight = (r.velRight[0] + r.velRight[2]) / 2;
    r.headingDriftDegPerSec = float((h2 - h1) / (SAMPLES * 0.05));
    r.valid = true;

    ui::publishDriveDiag(r);
    ui::setTab(ui::TAB_MOTORS);
}

void autonNone() {}

// ---------------------------------------------------------------------------
// selector registry — order = button order on the SELECT tab
// ---------------------------------------------------------------------------

const AutonRoutine AUTON_LIST[] = {
    {"None", autonNone},
    {"Turn 135 CW", turn135}, // retained angular benchmark
    {"Forward 48", forward48}, // retained translation benchmark
    {"Turn 90 CW", turn90}, // retained angular benchmark
    {"Turn 180 CW", turn180}, // retained angular benchmark
    {"Elims Opener", elims}, // reuse existing slot; enabled autonomous only
    {"Solo AWP", soloAWP},
    {"Left Qual", leftQual},
    {"Right Qual", rightQual},
    {"Skills", skills},
    {"Compare Drive", compareDrive},
    {"Drive Diag", driveDiag},
    {"Swing Benchmark", swingBenchmark},
};

const int AUTON_COUNT = sizeof(AUTON_LIST) / sizeof(AUTON_LIST[0]);

bool routineReady(int index) {
    if (index < 0 || index >= AUTON_COUNT) return false;
    // Elims opener and retained benchmarks only; legacy routes stay blocked.
    return index == 0 || ((index == DEFAULT_AUTON_INDEX || index == FORWARD_TEST_INDEX || index == TURN_90_TEST_INDEX ||
                          index == TURN_180_TEST_INDEX || index == ELIMS_OPENER_INDEX ||
                          index == TURN_135_TEST_INDEX || index == SWING_TEST_INDEX ||
                          index == SOLO_AWP_INDEX) && robot::navigationReady());
}

void cancelRoutine() {
    motiontest::cancel();
    routeActive.store(false);
    routeFault.store(true);
}

void runRoutine(int index) {
    // No screen task, driver callback or startup code may execute a route.
    if (!pros::competition::is_autonomous() || pros::competition::is_disabled()) return;
    if (index < 0 || index >= AUTON_COUNT) return;
    cascade_bringup::stop();
    if (index != 0 && (!routineReady(index) || pros::competition::is_disabled())) {
        controller.rumble("---");
        std::printf("AUTON_BLOCKED,calibrate rebuilt odometry before motion\n");
        chassis.setDrive(0, 0);
        return;
    }
    routeFault.store(false);
    routeActive.store(index != 0);
    if (index == ELIMS_OPENER_INDEX)
        motiontest::runAuton("Elims Opener", {-6.375f,-14.5f,180}, AUTON_LIST[index].run);
    else if (index == SOLO_AWP_INDEX)
        motiontest::runAuton("Solo AWP", {-6.375f,-14.5f,180}, AUTON_LIST[index].run);
    else if (index == SWING_TEST_INDEX)
        motiontest::runAuton("Swing Benchmark", {0,0,300}, AUTON_LIST[index].run);
    else AUTON_LIST[index].run();
    routeActive.store(false);
}
