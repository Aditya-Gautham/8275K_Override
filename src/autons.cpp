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
    if (!motiontest::allowed()) return; // Only the registered autonomous worker may enter.
    ui::clearAutonPoseReport();
    chassis.setPose(-6.75, -63.75, 180);
    cascade_bringup::startMoveToHeight(11.0); // Lift and reverse together; lift faults are report-only.

    // Jerry (73): first endpoint is the robot center. Drive backwards to it.
    chassis.moveToPoint(-6.75, -60, 1000, {.forwards = false, .minSpeed = 30});

    // Face opposite the next travel direction for the reverse diagonal leg.
    chassis.turnToHeading(145, 400, {.minSpeed = 60, .pidSelector = 0});
    // Hand-tuned reverse endpoint; keep this robot-center target as tested.
    chassis.moveToPoint(-24, -48, 1000, {.forwards = false, .minSpeed = 45});

    if (!pros::competition::is_autonomous() || pros::competition::is_disabled() || routeFault.load()) return;
    if (!motiontest::stopped()) return; // Do not release on an unacknowledged motor stop.
    pros::delay(250); // Wait 500 ms
    manualClaw.open(); // No tolerance/lift-success gate; each preceding motion has stopped.
    pros::delay(500); // Wait 500 ms
    // Retreat forwards while returning the open claw/lift home, like driver Y.
    cascade_bringup::stop(); // Replace any still-running raise request.
    cascade_bringup::startMoveToHeight(4.0); // Same home target/tolerance/approach as Y.
    // move away from alliance goal
    chassis.moveToPoint(-8, -48, 1000, {.forwards = true, .minSpeed = 45});
    // turn towards pin cone combo
    chassis.turnToHeading(300, 2000, {.minSpeed = 30, .pidSelector = 3});
    // drive to the pin cone combo
    chassis.moveToPoint(13, -59.5, 2000, {.forwards = false, .maxSpeed = 127});
    chassis.swingToHeading(180, lemlib::DriveSide::LEFT, 1000, {.direction = lemlib::AngularDirection::CW_CLOCKWISE, .maxSpeed = 127}, false);
    const auto finalPose = chassis.getPose();
    ui::reportAutonPose(finalPose.x, finalPose.y, finalPose.theta);
}

void swingBenchmark() {
    if (!motiontest::allowed()) return;
    ui::clearAutonPoseReport();
    chassis.setPose(0, 0, 300); // Repeatable 120-degree swing to 180.
    chassis.swingToHeading(225, lemlib::DriveSide::LEFT, 1000, {.direction = lemlib::AngularDirection::CW_CLOCKWISE, .maxSpeed = 127}, false);
    const auto finalPose = chassis.getPose();
    ui::reportAutonPose(finalPose.x, finalPose.y, finalPose.theta);
}

void soloAWP() {
    // TODO(route): measure the real starting pose against the field perimeter
    chassis.setPose(6, -12, 180);
    distanceOdom.syncToPods();
    chassis.moveToPoint(6, -16, 1500, {.minSpeed = 30, .earlyExitRange = 2});
    chassis.moveToPoint(6, -10, 1500, {.forwards = false, .minSpeed = 30, .earlyExitRange = 2});
    chassis.turnToPoint(19, -1, 1500, {.forwards = false, .minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(19, -1, 1500, {.forwards = false, .minSpeed = 30, .earlyExitRange = 2});
    pros::delay(1500);
    chassis.moveToPoint(12, -7, 1500, {.minSpeed = 30, .earlyExitRange = 2});
    chassis.turnToPoint(19.5, -14, 1500, {.forwards = false, .minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(19.5, -14, 1500, {.forwards = false, .minSpeed = 30, .earlyExitRange = 2});
    chassis.swingToHeading(0, DriveSide::LEFT, 2000, {.minSpeed = 80});
    pros::delay(800);
    //chassis.turnToPoint(12, -8, 1500, {.minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(12, -8, 1500, {.minSpeed = 30, .earlyExitRange = 2, .pidSelector = 1});
    chassis.turnToPoint(19, -1, 1500, {.forwards = false, .minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(19, -1, 1500, {.forwards = false, .minSpeed = 30, .earlyExitRange = 2});
    chassis.turnToPoint(-12, -7, 1500, {.minSpeed = 25, .earlyExitRange = 2});
    chassis.moveToPoint(-12, -8, 1500);
    chassis.turnToPoint(-17, -13, 1500, {.forwards = false, .minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(-17, -13, 1500, {.forwards = false, .minSpeed = 30, .earlyExitRange = 2});
    chassis.swingToHeading(0, DriveSide::RIGHT, 2000, {.minSpeed = 80});
    pros::delay(800);
    chassis.moveToPoint(-12, -8, 1500, {.minSpeed = 30, .earlyExitRange = 2, .pidSelector = 1});
    chassis.turnToPoint(-19, -1, 1500, {.forwards = false, .minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(-19, -1, 1500, {.forwards = false, .minSpeed = 30, .earlyExitRange = 2});


    // Example of the new one-call wall reset (replaces resetPositionLeft/
    // Right/Front x Always x Skills). Use whenever near-stationary with walls
    // in view — e.g. right after backing into a Loader:
    // wallloc::resetFromWalls();
    // or only specific sensors:
    // wallloc::resetFromWalls(wallloc::maskOf(cfg::DS_BACK) | wallloc::maskOf(cfg::DS_LEFT));

    // TODO(route): score preload -> 7+ pins your side -> spread across 3 goals
    // TODO(route): END CLEAR OF THE PERIMETER (SC8c) — finish with an inward
    // move, e.g.: chassis.moveToPoint(<x>, <y>, 800, {.minSpeed = 40});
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
    routeFault.store(false);
    routeActive.store(index != 0);
    if (index == ELIMS_OPENER_INDEX)
        motiontest::runAuton("Elims Opener", {-6.75f,-63.75f,180}, AUTON_LIST[index].run);
    else if (index == SWING_TEST_INDEX)
        motiontest::runAuton("Swing Benchmark", {0,0,300}, AUTON_LIST[index].run);
    else AUTON_LIST[index].run();
    routeActive.store(false);
}
