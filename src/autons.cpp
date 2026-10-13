#include "autons.h"

#include <cmath>
#include <cstdio>

#include "main.h"
#include "pros/rtos.hpp"
#include "robot/distance_odom.hpp"
#include "robot/lift.hpp"
#include "robot/screen_ui.hpp"
#include "robot/telemetry.hpp"
#include "robot/wall_localizer.hpp"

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

void soloAWP() {
    // TODO(route): measure the real starting pose against the field perimeter
    chassis.setPose(6, -12, 180);
    distanceOdom.syncToPods();
    chassis.moveToPoint(6, -14, 1500, {.minSpeed = 30, .earlyExitRange = 2});
    chassis.turnToPoint(20, -20, 1500, {.forwards = false, .minSpeed = 30, .earlyExitRange = 3});
    chassis.moveToPoint(20, -20, 1500, {.forwards = false, .minSpeed = 25, .earlyExitRange = 2});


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
        chassis.moveToPoint(0, 12, 3000, {.maxSpeed = 80});
        chassis.turnToHeading(90, 1500);
        chassis.moveToPoint(36, 12, 3000, {.maxSpeed = 80});
        chassis.turnToHeading(180, 1500);
        chassis.moveToPoint(36, -24, 3000, {.maxSpeed = 80});
        chassis.turnToHeading(270, 1500);
        chassis.moveToPoint(0, -24, 3000, {.maxSpeed = 80});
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

/**
 * Lift preset check: visits every LiftHeight in table order, pausing at each
 * so you can eyeball it against the real pin/goal, then returns to DOWN.
 * The laptop log gets one line per stage (time to arrive + final error) and
 * the `lift` column shows the motion for tuning LIFT_KP / LIFT_MIN_SPEED_UP / _DOWN.
 * Drivetrain never moves. Start with the lift fully down.
 */
void liftTest() {
    constexpr int STAGE_TIMEOUT_MS = 3000, PAUSE_MS = 1500;
    char note[64];

    // fail loudly instead of sitting there: long rumble + a line in the log
    if (!lift::sensorOk()) {
        tlm::step("ABORT: lift rotation sensor not detected - set cfg::LIFT_ROTATION_PORT");
        controller.rumble("---");
        return;
    }
    bool cascadePlugged = true;
    for (double t : cascade.get_temperature_all()) cascadePlugged &= std::isfinite(t);
    if (!cascadePlugged) {
        tlm::step("ABORT: a cascade motor is not detected - check cfg::CASCADE_MOTOR_PORTS");
        controller.rumble("---");
        return;
    }

    for (int i = 0; i < int(cfg::LiftHeight::COUNT); i++) {
        tlm::step(cfg::LIFT_HEIGHT_NAMES[i]);
        const std::uint32_t t0 = pros::millis();
        const bool arrived = lift::goToAndWait(cfg::LiftHeight(i), STAGE_TIMEOUT_MS);
        const std::uint32_t took = pros::millis() - t0;
        pros::delay(PAUSE_MS); // look at it; also lets any sag/overshoot show up

        snprintf(note, sizeof(note), "  %s in %.2fs, resting error %+.0f deg", arrived ? "arrived" : "TIMED OUT",
                 took / 1000.0f, cfg::LIFT_HEIGHT_DEG[i] - lift::position());
        tlm::step(note);
    }

    tlm::step("DOWN (finish)");
    lift::goToAndWait(cfg::LiftHeight::DOWN, STAGE_TIMEOUT_MS);
}

void autonNone() {}

// ---------------------------------------------------------------------------
// selector registry — order = button order on the SELECT tab
// ---------------------------------------------------------------------------

const AutonRoutine AUTON_LIST[] = {
    {"Solo AWP", soloAWP}, // default: no motion on the rebuilt robot
    {"Solo AWP", soloAWP},
    {"Left Qual", leftQual},
    {"Right Qual", rightQual},
    {"Skills", skills},
    {"Compare Drive", compareDrive},
    {"Drive Diag", driveDiag},
    {"Lift Test", liftTest},
    {"None", autonNone},
};

const int AUTON_COUNT = sizeof(AUTON_LIST) / sizeof(AUTON_LIST[0]);

void runRoutine(int index) {
    if (index < 0 || index >= AUTON_COUNT) return;
    tlm::begin(AUTON_LIST[index].name);
    AUTON_LIST[index].run();
    // keep logging until the last (async) motion settles. Not waitUntilDone():
    // that never returns for routines that ran no motion at all.
    while (chassis.isInMotion()) pros::delay(10);
    tlm::end();
    lift::release(); // RUN-button tests hand the cascade back to the driver
}
