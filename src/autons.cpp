#include "autons.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <atomic>

#include "main.h"
#include "pros/rtos.hpp"
#include "robot/distance_odom.hpp"
#include "subsystems/cascade.hpp"
#include "robot/superstructure.hpp" // ratchet claw + colour-sensor toggle (Solo AWP)
#include "robot/screen_ui.hpp"
#include "robot/telemetry.hpp"
#include "robot/motion_runner.hpp"
#include "robot/auton_geometry.hpp"
#include "robot/wall_localizer.hpp"
#include "lemlib/chassis/odom.hpp"

ASSET(pure_pursuit_benchmark_txt);
ASSET(prog_skills_pursuit_txt);

namespace {
std::atomic<bool> routeActive {false}, routeFault {false};

/** Seed the start pose, unless ZERO was pressed on the SELECT tab: then the
 * pose tracked while the robot was pushed out of the jig is kept instead. */
void startPose(float x, float y, float theta) {
    if (ui::setupPoseArmed()) return;
    chassis.setPose(x, y, theta);
}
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
    return !routeFault.load() && robot::navigationReady() && robot::autonomousEnabled();
}

// Solo AWP (and the mirrored Elims) are written in a frame whose origin is
// 48 in south of field center: field y = route y - 48. The wall localizer
// works in the field frame, so a reset converts the pose, corrects it from
// the walls, and converts it back. Takes ~80 ms (3 samples x 10 ms x 4 sensors);
// call it only while the robot is stationary.
constexpr float ROUTE_FRAME_Y_OFFSET = -48; // field y = route y + this
constexpr float WALL_RESET_MAX_CORRECTION = 6; // in; a bigger jump is a bad reading, not drift
// The localizer ray-casts from the sensor at the real heading, so a crooked
// robot is handled geometrically (not just a cosine). What limits it is the
// incidence gate: the default 10 deg would reject a robot 25 deg off after a
// chained swing, so route resets accept up to 30 deg. Noise grows with the
// angle (cfg::R_PER_DEG), and the 6 in guard above catches anything silly.
constexpr float ROUTE_RESET_MAX_INCIDENCE = 30; // deg
// Use only the operator-confirmed clear right beam at this Skills matchloader.
// Back is intentionally excluded; do not extend this exception to other stops.
constexpr uint8_t MATCHLOADER_WALL_SENSORS =
    wallloc::maskOf(cfg::DS_RIGHT);

/** Wall reset in the route frame. Each axis is accepted on its own: a
 * correction larger than WALL_RESET_MAX_CORRECTION on one axis is a bad
 * reading on that axis and is dropped, while the other axis still applies.
 * Returns the number of axes actually corrected (0, 1 or 2). */
int wallReset(uint8_t sensorMask = wallloc::ALL_SENSORS, bool clearWallVerified = false) {
    if (!motiontest::allowed()) return 0;
    const lemlib::Pose before = chassis.getPose();
    chassis.setPose(before.x, before.y + ROUTE_FRAME_Y_OFFSET, before.theta);
    wallloc::ResetReport resetReport;
    const int measured = wallloc::resetFromWalls(sensorMask, ROUTE_RESET_MAX_INCIDENCE, 3, 10,
                                                clearWallVerified, &resetReport);
    lemlib::Pose after = chassis.getPose();
    after.y -= ROUTE_FRAME_Y_OFFSET;
    const float dx = after.x - before.x, dy = after.y - before.y;
    const bool useX = measured > 0 && std::fabs(dx) > 1e-3f && std::fabs(dx) <= WALL_RESET_MAX_CORRECTION;
    const bool useY = measured > 0 && std::fabs(dy) > 1e-3f && std::fabs(dy) <= WALL_RESET_MAX_CORRECTION;
    // one status per sensor (F B L R) so a skipped or one-axis reset says why:
    // OK, --=disabled, N/A=no reading, RNG, CONF=sensor confidence too low,
    // ANG=too oblique, TOG=toggle, OBS=loader, GOAL=goal shadow, OFF=raycast
    // missed the field. An OK sensor also prints the route-frame coordinate
    // it implies (x=.. or y=..) so it can be compared against the pose.
    char why[112] = "";
    for (int i = 0; i < cfg::DS_COUNT; i++) {
        if (!(sensorMask & wallloc::maskOf(i))) continue;
        const wallloc::Observation& o = resetReport.observations[i];
        const size_t used = std::strlen(why);
        if (o.ok()) {
            std::snprintf(why + used, sizeof(why) - used, " %s=OK/%.0f %c=%.1f", cfg::DISTANCE_SENSOR_NAMES[i],
                          o.measured, o.isX ? 'x' : 'y', o.isX ? o.value : o.value - ROUTE_FRAME_Y_OFFSET);
        } else {
            std::snprintf(why + used, sizeof(why) - used, " %s=%s/%.0f", cfg::DISTANCE_SENSOR_NAMES[i],
                          wallloc::statusLabel(o.status), o.measured);
        }
    }
    const float newX = useX ? after.x : before.x, newY = useY ? after.y : before.y;
    chassis.setPose(newX, newY, before.theta);
    ui::reportDistanceReset(resetReport, before.x, before.y, newX, newY, useX, useY,
        !std::isfinite(dx) || std::fabs(dx) > WALL_RESET_MAX_CORRECTION,
        !std::isfinite(dy) || std::fabs(dy) > WALL_RESET_MAX_CORRECTION);
    const int axes = int(useX) + int(useY);
    std::printf("WALL RESET %s pose (%.1f, %.1f) hdg=%.0f dx=%.1f%s dy=%.1f%s%s\n",
                axes == 0 ? "skipped:" : axes == 1 ? "1 axis:" : "2 axes:", before.x, before.y, before.theta,
                dx, useX ? "" : "(no)", dy, useY ? "" : "(no)", why);
    return axes;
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
 * Legacy match/Skills paths retain their drive geometry and independent lift
 * moves. Scoring, pickup and toggle actuation need to be authored for the
 * rebuilt robot before these paths are used as scoring routines.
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
    startPose(-6.55, -14, 139.32); // ZERO on the SELECT tab overrides this
    if (!waitAuton(550)) return; // elims waits through waitAuton so a disable stops the route
    cascade_bringup::stop();
    cascade_bringup::moveToHeight(9); // raise preload while driving
    chassis.moveToPoint(-6, -10, 1000, {.forwards = false, .minSpeed = 40, .earlyExitRange = 2});
    // backward to the first goal, score preload
    chassis.turnToPoint(-20, -2, 500, {.forwards = false, .minSpeed = 10, .earlyExitRange = 3});
    chassis.moveToPoint(-20, -2, 650, {.forwards = false, .minSpeed = 40, .earlyExitRange = 2});
    cascade_bringup::stop();
    cascade_bringup::moveToHeight(5);
    if (!waitAuton(300)) return;
    if (!motiontest::allowed()) return;
    if (!waitAuton(150)) return; // score preload
    // move away, lower for the first pin-cone pickup
    chassis.moveToPoint(-12, -4, 1000, {.minSpeed = 30, .earlyExitRange = 2});
    cascade_bringup::stop();
    cascade_bringup::moveToHeight(3);
    // backward to the first pin cone combo, swing onto it, grab
    chassis.turnToPoint(-16.5, -11, 500, {.forwards = false, .minSpeed = 10, .earlyExitRange = 3});
    chassis.moveToPoint(-16.5, -11, 1000, {.forwards = false, .minSpeed = 25, .earlyExitRange = 2});
    chassis.swingToHeading(0, DriveSide::RIGHT, 650, {.minSpeed = 80});
    cascade_bringup::stop();
    cascade_bringup::moveToHeight(14);
    chassis.moveToPoint(-12.5, -8.5, 1500, {.minSpeed = 50, .earlyExitRange = 3, .pidSelector = 1});
    // backward to the first goal again, score the combo
    chassis.turnToPoint(-20, -2, 1500, {.forwards = false, .minSpeed = 10, .earlyExitRange = 3, .pidSelector = 1});
    chassis.moveToPoint(-20, -2, 650, {.forwards = false, .minSpeed = 50, .earlyExitRange = 2});
    cascade_bringup::stop();
    cascade_bringup::moveToHeight(7);
    if (!waitAuton(500)) return;
    if (!motiontest::allowed()) return;
    cascade_bringup::stop();
    // cross to the other side, lower for the second pickup
    chassis.moveToPoint(8, -4, 1500, {.minSpeed = 30, .earlyExitRange = 2, .pidSelector = 1});
    cascade_bringup::moveToHeight(3);
    // backward to the second pin cone combo, swing onto it, grab
    chassis.turnToPoint(16.5, -11, 500, {.forwards = false, .minSpeed = 10, .earlyExitRange = 3, .pidSelector = 3});
    chassis.moveToPoint(16.5, -11, 1400, {.forwards = false, .minSpeed = 25, .earlyExitRange = 2});
    chassis.swingToHeading(0, DriveSide::LEFT, 650, {.minSpeed = 80});
    cascade_bringup::stop();
    cascade_bringup::moveToHeight(8); // raise for the goal
    chassis.moveToPoint(12.5, -8.5, 1000, {.minSpeed = 50, .earlyExitRange = 2, .pidSelector = 1});
    // backward to the alliance goal, score the combo
    chassis.turnToPoint(-38, -12, 500, {.forwards = false, .minSpeed = 10, .earlyExitRange = 3});
    chassis.moveToPoint(-38, -12, 1000, {.forwards = false, .minSpeed = 40, .earlyExitRange = 2, .pidSelector = 0});
    cascade_bringup::moveToHeight(22); // raise for the goal
    // move to alliance goal
    chassis.turnToPoint(-24, 0, 750, {.forwards = false, .maxSpeed = 50, .minSpeed = 10, .earlyExitRange = 2});
    chassis.moveToPoint(-24, 0, 600, {.forwards = false, .minSpeed = 40, .earlyExitRange = 2});
    cascade_bringup::stop();
    cascade_bringup::moveToHeight(8);
    if (!waitAuton(450)) return;
    if (!motiontest::allowed()) return;
    cascade_bringup::stop();
    //chassis.moveToPoint(-48, 48, 2000, {.forwards = true, .minSpeed = 127, .earlyExitRange = 4, .pidSelector = 1});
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

void fourPinStack() {
    motiontest::asyncMotions(true); // Queue drive moves so route delays and lift requests can overlap them.
    startPose(7.8, -14.5, 215);
    distanceOdom.syncToPods();
    cascade_bringup::moveToHeight(8.5);
    pros::delay(300);
    chassis.moveToPoint(22, -2, 850, {.forwards = false, .minSpeed = 15});
    pros::delay(500);
    cascade_bringup::stop();
    pros::delay(200);
    // score preload
    // move away, lower for the first pin-cone pickup
    chassis.moveToPoint(11, -8, 1500, {.minSpeed = 45, .earlyExitRange = 2});
    cascade_bringup::stop();
    pros::delay(100);
    cascade_bringup::moveToHeight(2.75);
    // backward to the first pin cone combo, swing onto it, grab
    chassis.turnToPoint(14.5, -11.5, 1500, {.forwards = false, .minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(14.5, -11.5, 1400, {.forwards = false, .minSpeed = 35, .earlyExitRange = 2});
    chassis.swingToHeading(0, DriveSide::LEFT, 750, {.minSpeed = 70, .earlyExitRange = 5});
    chassis.waitUntilDone();
    cascade_bringup::stop();
    pros::delay(100);
    cascade_bringup::moveToHeight(16, 10000, {.minVoltage = 8});
    pros::delay(400);
    //chassis.moveToPoint(17, -8, 1500, {.maxSpeed = 60, .minSpeed = 5, .earlyExitRange = 1, .pidSelector = 1});
    chassis.moveToPoint(10, -5, 1500, {.minSpeed = 55, .earlyExitRange = 4, .pidSelector = 1});
    // backward to the first goal again, score the combo
    chassis.turnToPoint(20, 0, 1500, {.forwards = false, .minSpeed = 30, .earlyExitRange = 3, .pidSelector = 1});
    cascade_bringup::stop();
    cascade_bringup::moveToHeight(12.5);
    chassis.moveToPoint(20, 0, 600, {.forwards = false, .minSpeed = 30});
    cascade_bringup::stop();
    pros::delay(300);
    cascade_bringup::moveToHeight(7);
    pros::delay(300);
    pros::delay(200);
    cascade_bringup::stop();
    chassis.moveToPoint(10, 0, 1500, {.minSpeed = 35, .earlyExitRange = 1});
    chassis.turnToPoint(18.5, 19.25, 1500, {.forwards = false, .minSpeed = 10, .earlyExitRange = 1, .pidSelector = 1});
    cascade_bringup::moveToHeight(2.5);
    chassis.moveToPoint(18.5, 19.25, 2000, {.forwards = false, .maxSpeed = 45, .minSpeed = 10, .earlyExitRange = 1});
    chassis.waitUntil(21);
    cascade_bringup::stop();
    chassis.moveToPoint(24, 24.5, 2000, {.forwards = false, .minSpeed = 35, .earlyExitRange = 1});
    //chassis.moveToPoint(23, 23, 1500, {.forwards = false, .minSpeed = 30, .earlyExitRange = 1});
    pros::delay(150);
    cascade_bringup::moveToHeight(18);
    chassis.turnToPoint(24.5, 3, 1500, {.forwards = false, .maxSpeed = 60, .minSpeed = 20, .earlyExitRange = 1});
    chassis.moveToPoint(24.5, 3, 1150, {.forwards = false, .minSpeed = 30});
    cascade_bringup::stop();
    pros::delay(700);
    cascade_bringup::moveToHeight(13);
    pros::delay(300);
    pros::delay(250);
    cascade_bringup::stop();
    chassis.moveToPoint(24, 14, 1200, {.minSpeed = 30, .earlyExitRange = 2});
    chassis.turnToPoint(41, 4.5, 1500, {.forwards = false, .minSpeed = 10, .earlyExitRange = 1, .pidSelector = 1});
    cascade_bringup::moveToHeight(2.5);
    chassis.moveToPoint(41, 4.5, 2000, {.forwards = false, .maxSpeed = 45, .minSpeed = 10, .earlyExitRange = 1});
    chassis.waitUntil(21.5);
    cascade_bringup::stop();
    chassis.moveToPoint(47.75, 0, 2000, {.forwards = false, .minSpeed = 35, .earlyExitRange = 1});
    //chassis.moveToPoint(46.5, -0.5, 1500, {.forwards = false, .minSpeed = 30, .earlyExitRange = 1});
    pros::delay(200);
    cascade_bringup::moveToHeight(24);
    chassis.turnToPoint(27, -0.5, 1500, {.forwards = false, .minSpeed = 10, .earlyExitRange = 3, .pidSelector = 2});
    chassis.moveToPoint(27, -0.5, 1200, {.forwards = false, .minSpeed = 30});
    pros::delay(600);
    cascade_bringup::stop();
    cascade_bringup::moveToHeight(18);
    pros::delay(200);
    pros::delay(200);
}

// Solo AWP start gate. The robot only drives once the colour sensor has
// confirmed the toggle shows our alliance colour (RED/BLUE on the SELECT tab).
// true  = no match (timeout, sensor or motor fault) means the route does not start.
// false = wait for the toggle, then run the route whatever the result.
constexpr bool SOLO_AWP_REQUIRE_TOGGLE = true;
constexpr uint32_t SOLO_AWP_TOGGLE_TIMEOUT_MS = 2500; // alignToAlliance allows up to 10000

// Rebuilt-robot calls used here:
//   claw.intake() / claw.outtake()     ratchet claw: pull in / let go (replaces manualClaw close / open)
//   cascade_bringup::moveToHeight(h)   lift UP to h; it never drives down, and the lift's bottom is 6.0 in
//   cascade_bringup::returnToBottom()  the only way to lower: all the way down for a pickup
void soloAWP() {
    motiontest::asyncMotions(true); // moves return at once; delays/claw/lift after a move run DURING it
    startPose(5.5, -15, 180);
    distanceOdom.syncToPods();
    auto& claw = superstructure.claw();
    //claw.intake(); // intaking from the very first instant: grips the preload

    // Toggle first. It shares a motor with the lift, so it must finish before
    // the first lift request, and nothing drives until it reports a match.
    const auto toggled = superstructure.activeToggle().alignToAlliance(SOLO_AWP_TOGGLE_TIMEOUT_MS);
    if (toggled != robot::subsystems::ActiveToggle::Result::Matched) {
        std::printf("SOLO AWP: toggle not matched (result %d)%s\n", int(toggled),
                    SOLO_AWP_REQUIRE_TOGGLE ? ", route not started" : ", continuing");
        if (SOLO_AWP_REQUIRE_TOGGLE) { claw.stop(); return; }
    }
    if (!motiontest::allowed()) return;

    // back into the first goal, raise, let go of the preload
    chassis.moveToPoint(22, -1, 1200, {.forwards = false, .minSpeed = 45, .pidSelector = 1});
    cascade_bringup::moveToHeight(14);
    pros::delay(900);
    cascade_bringup::stop();
    cascade_bringup::lowerToHeight(9.5); // lower target: moveToHeight only raises, so the lift holds 8.5
    pros::delay(250);
    claw.outtake(); // goal 1: release the preload
    pros::delay(150);
    // move away, drop the lift for the first pin-cone pickup
    chassis.moveToPoint(11, -8, 1500, {.minSpeed = 45, .earlyExitRange = 2});
    cascade_bringup::stop();
    pros::delay(100);
    cascade_bringup::returnToBottom4V();
    claw.intakeOverride(); // jaws pulling in before it reaches the pin
    // backward to the first pin cone combo, swing onto it, grab
    chassis.turnToPoint(14.75, -11.25, 1500, {.forwards = false, .minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(14.75, -11.25, 1400, {.forwards = false, .minSpeed = 35, .earlyExitRange = 2});
    chassis.swingToHeading(0, DriveSide::LEFT, 700, {.minSpeed = 90, .earlyExitRange = 5});
    chassis.waitUntilDone();
    claw.intakeOverride(); // grab at a full 12 V, no drop to 3 V
    cascade_bringup::stop();
    pros::delay(100);
    cascade_bringup::moveToHeight(17.5);
    //chassis.turnToPoint(12, -8, 1500, {.minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(35, -10, 1500, {.minSpeed = 55, .earlyExitRange = 4, .pidSelector = 1});
    // backward to the first goal again, score the combo
    chassis.turnToPoint(26, -2, 1500, {.forwards = false, .minSpeed = 30, .earlyExitRange = 3, .pidSelector = 1});
    chassis.moveToPoint(26, -2, 950, {.forwards = false, .minSpeed = 40});
    //chassis.moveToPoint(21, -1, 1500, {.forwards = false, .maxSpeed = 80, .minSpeed = 35, .earlyExitRange = 2, .pidSelector = 1});
    pros::delay(550);
    cascade_bringup::stop();
    cascade_bringup::lowerToHeight(11); // lower target: holds 12.5
    pros::delay(200);
    claw.outtake(); // goal 1 again: score the combo
    pros::delay(200);
    cascade_bringup::stop();
    // cross to the other side, drop the lift for the second pickup
    //chassis.turnToPoint(-12, -7, 1500, {.minSpeed = 25, .earlyExitRange = 2});
    chassis.moveToPoint(39, -9, 1500, {.minSpeed = 40, .earlyExitRange = 5, .pidSelector = 1});
    //chassis.moveToPoint(-12, -9, 1500, {.minSpeed = 40, .earlyExitRange = 4, .pidSelector = 1});
    cascade_bringup::returnToBottom4V();
    // backward to the second pin cone combo, swing onto it, grab
    chassis.turnToPoint(45, 0, 1500, {.forwards = false, .direction = AngularDirection::CW_CLOCKWISE, .minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(45, 0, 1400, {.forwards = false, .minSpeed = 20, .earlyExitRange = 1});
    pros::delay(300);
    claw.intakeOverride(); // grab the combo at a full 12 V
    chassis.moveToPoint(26, 1.5, 1750, {.forwards = false, .minSpeed = 25, .pidSelector = 1});
    cascade_bringup::stop();
    cascade_bringup::moveToHeight(23); // raise for the goal
    pros::delay(1400);
    cascade_bringup::stop();
    cascade_bringup::returnToBottom4V();
    pros::delay(200);
    claw.outtake(); // goal 2: score the combo
    pros::delay(150);
    chassis.moveToPoint(40, 1.5, 1500, {.minSpeed = 20, .earlyExitRange = 2});
    pros::delay(50);
    //cascade_bringup::stop();
    //cascade_bringup::returnToBottom(); // was height 3
    claw.stop();
    // TEST: normal turn gains here (was .pidSelector = 1, the hotter short-turn gains)
    chassis.turnToPoint(22.5, 23.5, 1500, {.forwards = false, .minSpeed = 15, .earlyExitRange = 2, .pidSelector = 1});
    chassis.moveToPoint(22.5, 23.5, 1500, {.forwards = false, .minSpeed = 20, .earlyExitRange = 1});
    chassis.waitUntil(22);
    claw.intakeOverride(); // grab the last pin at a full 12 V
    pros::delay(150);
    cascade_bringup::stop();
    cascade_bringup::moveToHeight(31); // raise for the goal
    pros::delay(200);
    chassis.turnToPoint(21.5, 0, 1500, {.forwards = false, .pidSelector = 2});
    chassis.moveToPoint(21.5, 5, 1850, {.forwards = false, .minSpeed = 40});
    pros::delay(1250);
    cascade_bringup::returnToBottom4V();
    claw.outtake(); // goal 3: score the last pin
    pros::delay(150);

    /*
    chassis.moveToPoint(-8, 0, 1500, {.minSpeed = 45, .earlyExitRange = 3, .pidSelector = 1});
    cascade_bringup::stop();
    cascade_bringup::moveToHeight(20); // raise for the goal
    // backward to the second goal, score the combo
    chassis.turnToPoint(-19, 0, 1500, {.forwards = false, .minSpeed = 25, .earlyExitRange = 2, .pidSelector = 1});
    chassis.moveToPoint(-19, 0, 900, {.forwards = false, .minSpeed = 45, .earlyExitRange = 2});
    pros::delay(550);
    cascade_bringup::stop();
    cascade_bringup::lowerToHeight(13); // lower target: holds 16
    // wallReset(); // Distance reset temporarily disabled.
    pros::delay(200);
    claw.outtake(); // goal 2: score the combo
    pros::delay(150);
    cascade_bringup::stop();
    chassis.moveToPoint(-7, -3, 1500, {.minSpeed = 40, .earlyExitRange = 2});
    cascade_bringup::returnToBottom4V(); // was height 3
    chassis.turnToPoint(23.5, 25.5, 1500, {.forwards = false, .minSpeed = 15, .earlyExitRange = 2});
    claw.stop();
    //chassis.moveToPoint(11, 19, 1500, {.forwards = false, .minSpeed = 15, .earlyExitRange = 2});
    chassis.moveToPoint(23.5, 25.5, 1500, {.forwards = false, .minSpeed = 25, .earlyExitRange = 2});
    chassis.waitUntil(28);
    claw.intake(); // grab the last pin
    pros::delay(150);
    cascade_bringup::stop();
    cascade_bringup::moveToHeight(20);
    //chassis.turnToPoint(-20, 21, 1500, {.forwards = false, .minSpeed = 20, .earlyExitRange = 2});
    chassis.moveToPoint(45, 71, 1150, {.forwards = false, .minSpeed = 35, .pidSelector = 1});
    pros::delay(950);
    cascade_bringup::stop();
    cascade_bringup::lowerToHeight(14); // lower target: holds 18
    pros::delay(200);
    claw.outtake();
    chassis.moveToPoint(44, 63, 1300, {.minSpeed = 60, .earlyExitRange = 4, .pidSelector = 1});
    chassis.moveToPoint(65, 62, 1400, {.minSpeed = 60, .pidSelector = 1});
    if (toggled != robot::subsystems::ActiveToggle::Result::Matched) {
        std::printf("SOLO AWP: toggle not matched (result %d)%s\n", int(toggled),
                    SOLO_AWP_REQUIRE_TOGGLE ? ", route not started" : ", continuing");
        if (SOLO_AWP_REQUIRE_TOGGLE) { claw.stop(); return; }
    }
    if (!motiontest::allowed()) return;
     // goal 3: score the last pin
    /*chassis.moveToPoint(24, 3, 1100, {.forwards = false, .minSpeed = 45, .pidSelector = 1});
    pros::delay(900);
    cascade_bringup::stop();
    cascade_bringup::lowerToHeight(19); // lower target: holds 18
    pros::delay(200);
    claw.outtake(); // goal 3: score the last pin
    */

/*    motiontest::asyncMotions(true); // moves return at once; delays/claw/lift after a move run DURING it
    startPose(5.5, -15, 180);
    distanceOdom.syncToPods();
    auto& claw = superstructure.claw();
    //claw.intake(); // intaking from the very first instant: grips the preload

    // Toggle first. It shares a motor with the lift, so it must finish before
    // the first lift request, and nothing drives until it reports a match.
    const auto toggled = superstructure.activeToggle().alignToAlliance(SOLO_AWP_TOGGLE_TIMEOUT_MS);
    if (toggled != robot::subsystems::ActiveToggle::Result::Matched) {
        std::printf("SOLO AWP: toggle not matched (result %d)%s\n", int(toggled),
                    SOLO_AWP_REQUIRE_TOGGLE ? ", route not started" : ", continuing");
        if (SOLO_AWP_REQUIRE_TOGGLE) { claw.stop(); return; }
    }
    if (!motiontest::allowed()) return;

    // back into the first goal, raise, let go of the preload
    chassis.moveToPoint(22, -1, 1200, {.forwards = false, .minSpeed = 45, .pidSelector = 1});
    cascade_bringup::moveToHeight(13);
    pros::delay(900);
    cascade_bringup::stop();
    cascade_bringup::lowerToHeight(9.5); // lower target: moveToHeight only raises, so the lift holds 8.5
    pros::delay(250);
    claw.outtake(); // goal 1: release the preload
    pros::delay(250);
    // move away, drop the lift for the first pin-cone pickup
    chassis.moveToPoint(11, -8, 1500, {.minSpeed = 45, .earlyExitRange = 2});
    cascade_bringup::stop();
    pros::delay(100);
    cascade_bringup::returnToBottom();
    claw.intake(); // jaws pulling in before it reaches the pin
    // backward to the first pin cone combo, swing onto it, grab
    chassis.turnToPoint(14.5, -11.5, 1500, {.forwards = false, .minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(14.5, -11.5, 1400, {.forwards = false, .minSpeed = 35, .earlyExitRange = 2});
    chassis.swingToHeading(0, DriveSide::LEFT, 750, {.minSpeed = 90, .earlyExitRange = 5});
    chassis.waitUntilDone();
    claw.intake(); // grab (was manualClaw.close())
    cascade_bringup::stop();
    pros::delay(100);
    cascade_bringup::moveToHeight(17.5);
    //chassis.turnToPoint(12, -8, 1500, {.minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(10, -5, 1500, {.minSpeed = 55, .earlyExitRange = 4, .pidSelector = 1});
    // backward to the first goal again, score the combo
    chassis.turnToPoint(20, 0, 1500, {.forwards = false, .minSpeed = 30, .earlyExitRange = 3, .pidSelector = 1});
    chassis.moveToPoint(20, 0, 850, {.forwards = false, .minSpeed = 40});
    //chassis.moveToPoint(21, -1, 1500, {.forwards = false, .maxSpeed = 80, .minSpeed = 35, .earlyExitRange = 2, .pidSelector = 1});
    pros::delay(450);
    cascade_bringup::stop();
    cascade_bringup::lowerToHeight(11); // lower target: holds 12.5
    pros::delay(200);
    claw.outtake(); // goal 1 again: score the combo
    pros::delay(200);
    cascade_bringup::stop();
    // cross to the other side, drop the lift for the second pickup
    //chassis.turnToPoint(-12, -7, 1500, {.minSpeed = 25, .earlyExitRange = 2});
    chassis.moveToPoint(5, -5, 1500, {.minSpeed = 120, .earlyExitRange = 5, .pidSelector = 1});
    chassis.moveToPoint(-12, -9, 1500, {.minSpeed = 40, .earlyExitRange = 4, .pidSelector = 1});
    cascade_bringup::returnToBottom(); // was height 2.75
    claw.intake();
    // backward to the second pin cone combo, swing onto it, grab
    chassis.turnToPoint(-17.5, -13, 1500, {.forwards = false, .direction = AngularDirection::CW_CLOCKWISE, .minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(-17.5, -13, 1400, {.forwards = false, .minSpeed = 35, .earlyExitRange = 2});
    chassis.swingToHeading(0, DriveSide::RIGHT, 650, {.minSpeed = 75, .earlyExitRange = 5});
    chassis.waitUntilDone();
    //wallReset(); // ~80 ms: back sensor south wall (Y), left sensor west wall (X)
    claw.intake(); // grab the combo
    cascade_bringup::stop();
    pros::delay(100);
    cascade_bringup::moveToHeight(20); // raise for the goal
    chassis.moveToPoint(-8, 0, 1500, {.minSpeed = 45, .earlyExitRange = 3, .pidSelector = 1});
    // backward to the second goal, score the combo
    chassis.turnToPoint(-19, 0, 1500, {.forwards = false, .minSpeed = 25, .earlyExitRange = 2, .pidSelector = 1});
    chassis.moveToPoint(-19, 0, 900, {.forwards = false, .minSpeed = 45, .earlyExitRange = 2});
    pros::delay(550);
    cascade_bringup::stop();
    cascade_bringup::lowerToHeight(13); // lower target: holds 16
    // wallReset(); // Distance reset temporarily disabled.
    pros::delay(200);
    claw.outtake(); // goal 2: score the combo
    pros::delay(150);
    cascade_bringup::stop();
    chassis.moveToPoint(-7, -3, 1500, {.minSpeed = 40, .earlyExitRange = 2});
    cascade_bringup::returnToBottom(); // was height 3
    chassis.turnToPoint(23.5, 25.5, 1500, {.forwards = false, .minSpeed = 15, .earlyExitRange = 2});
    claw.stop();
    //chassis.moveToPoint(11, 19, 1500, {.forwards = false, .minSpeed = 15, .earlyExitRange = 2});
    chassis.moveToPoint(23.5, 25.5, 1500, {.forwards = false, .minSpeed = 25, .earlyExitRange = 2});
    chassis.waitUntil(28);
    claw.intake(); // grab the last pin
    pros::delay(150);
    cascade_bringup::stop();
    cascade_bringup::moveToHeight(20);
    //chassis.turnToPoint(-20, 21, 1500, {.forwards = false, .minSpeed = 20, .earlyExitRange = 2});
    chassis.moveToPoint(45, 71, 1150, {.forwards = false, .minSpeed = 35, .pidSelector = 1});
    pros::delay(950);
    cascade_bringup::stop();
    cascade_bringup::lowerToHeight(14); // lower target: holds 18
    pros::delay(200);
    claw.outtake();
    chassis.moveToPoint(44, 63, 1300, {.minSpeed = 60, .earlyExitRange = 4, .pidSelector = 1});
    chassis.moveToPoint(65, 62, 1400, {.minSpeed = 60, .pidSelector = 1});
    if (toggled != robot::subsystems::ActiveToggle::Result::Matched) {
        std::printf("SOLO AWP: toggle not matched (result %d)%s\n", int(toggled),
                    SOLO_AWP_REQUIRE_TOGGLE ? ", route not started" : ", continuing");
        if (SOLO_AWP_REQUIRE_TOGGLE) { claw.stop(); return; }
    }
    if (!motiontest::allowed()) return;
     // goal 3: score the last pin
    /*chassis.moveToPoint(24, 3, 1100, {.forwards = false, .minSpeed = 45, .pidSelector = 1});
    pros::delay(900);
    cascade_bringup::stop();
    cascade_bringup::lowerToHeight(19); // lower target: holds 18
    pros::delay(200);
    claw.outtake(); // goal 3: score the last pin
    */
     // <- closes the block you commented out above ("move away, drop the lift..."). Delete this line and that /* together.
}

// Two-wall-pin Solo AWP from f3c4ef7 (December 18, 2026).
void soloAWP2() {
    motiontest::asyncMotions(true); // moves return at once; delays/claw/lift after a move run DURING it
    startPose(5.5, -15, 180);
    distanceOdom.syncToPods();
    auto& claw = superstructure.claw();
    //claw.intake(); // intaking from the very first instant: grips the preload

    // Toggle first. It shares a motor with the lift, so it must finish before
    // the first lift request, and nothing drives until it reports a match.
    const auto toggled = superstructure.activeToggle().alignToAlliance(SOLO_AWP_TOGGLE_TIMEOUT_MS);
    if (toggled != robot::subsystems::ActiveToggle::Result::Matched) {
        std::printf("SOLO AWP: toggle not matched (result %d)%s\n", int(toggled),
                    SOLO_AWP_REQUIRE_TOGGLE ? ", route not started" : ", continuing");
        if (SOLO_AWP_REQUIRE_TOGGLE) { claw.stop(); return; }
    }
    if (!motiontest::allowed()) return;

    // back into the first goal, raise, let go of the preload
    chassis.moveToPoint(22, -1, 1200, {.forwards = false, .minSpeed = 45, .pidSelector = 1});
    cascade_bringup::moveToHeight(13);
    pros::delay(900);
    cascade_bringup::stop();
    cascade_bringup::lowerToHeight(9.5); // lower target: moveToHeight only raises, so the lift holds 8.5
    pros::delay(250);
    claw.outtake(); // goal 1: release the preload
    pros::delay(250);
    // move away, drop the lift for the first pin-cone pickup
    chassis.moveToPoint(11, -8, 1500, {.minSpeed = 45, .earlyExitRange = 2});
    cascade_bringup::stop();
    pros::delay(100);
    cascade_bringup::returnToBottom();
    claw.intake(); // jaws pulling in before it reaches the pin
    // backward to the first pin cone combo, swing onto it, grab
    chassis.turnToPoint(14.5, -11.5, 1500, {.forwards = false, .minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(14.5, -11.5, 1400, {.forwards = false, .minSpeed = 35, .earlyExitRange = 2});
    chassis.swingToHeading(0, DriveSide::LEFT, 750, {.minSpeed = 90, .earlyExitRange = 5});
    chassis.waitUntilDone();
    claw.intake(); // grab (was manualClaw.close())
    cascade_bringup::stop();
    pros::delay(100);
    cascade_bringup::moveToHeight(17.5);
    //chassis.turnToPoint(12, -8, 1500, {.minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(10, -5, 1500, {.minSpeed = 55, .earlyExitRange = 4, .pidSelector = 1});
    // backward to the first goal again, score the combo
    chassis.turnToPoint(20, 0, 1500, {.forwards = false, .minSpeed = 30, .earlyExitRange = 3, .pidSelector = 1});
    chassis.moveToPoint(20, 0, 850, {.forwards = false, .minSpeed = 40});
    //chassis.moveToPoint(21, -1, 1500, {.forwards = false, .maxSpeed = 80, .minSpeed = 35, .earlyExitRange = 2, .pidSelector = 1});
    pros::delay(450);
    cascade_bringup::stop();
    cascade_bringup::lowerToHeight(11); // lower target: holds 12.5
    pros::delay(200);
    claw.outtake(); // goal 1 again: score the combo
    pros::delay(200);
    cascade_bringup::stop();
    // cross to the other side, drop the lift for the second pickup
    //chassis.turnToPoint(-12, -7, 1500, {.minSpeed = 25, .earlyExitRange = 2});
    chassis.moveToPoint(5, -5, 1500, {.minSpeed = 120, .earlyExitRange = 5, .pidSelector = 1});
    chassis.moveToPoint(-12, -9, 1500, {.minSpeed = 40, .earlyExitRange = 4, .pidSelector = 1});
    cascade_bringup::returnToBottom(); // was height 2.75
    claw.intake();
    // backward to the second pin cone combo, swing onto it, grab
    chassis.turnToPoint(-17.5, -13, 1500, {.forwards = false, .direction = AngularDirection::CW_CLOCKWISE, .minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(-17.5, -13, 1400, {.forwards = false, .minSpeed = 15, .earlyExitRange = 2});
    chassis.swingToHeading(0, DriveSide::RIGHT, 650, {.minSpeed = 75, .earlyExitRange = 5});
    chassis.waitUntilDone();
    //wallReset(); // ~80 ms: back sensor south wall (Y), left sensor west wall (X)
    claw.intake(); // grab the combo
    cascade_bringup::stop();
    pros::delay(100);
    cascade_bringup::moveToHeight(20); // raise for the goal
    chassis.moveToPoint(-8, 0, 1500, {.minSpeed = 45, .earlyExitRange = 3, .pidSelector = 1});
    // backward to the second goal, score the combo
    chassis.turnToPoint(-19, 0, 1500, {.forwards = false, .minSpeed = 15, .earlyExitRange = 1, .pidSelector = 1});
    chassis.moveToPoint(-19, 0, 900, {.forwards = false, .minSpeed = 45, .earlyExitRange = 2});
    pros::delay(550);
    cascade_bringup::stop();
    cascade_bringup::lowerToHeight(13); // lower target: holds 16
    // wallReset(); // Distance reset temporarily disabled.
    pros::delay(200);
    claw.outtake(); // goal 2: score the combo
    pros::delay(150);
    cascade_bringup::stop();
    chassis.moveToPoint(-7, -3, 1500, {.minSpeed = 40, .earlyExitRange = 2});
    cascade_bringup::returnToBottom(); // was height 3
    chassis.turnToPoint(23.5, 25.5, 1500, {.forwards = false, .minSpeed = 15, .earlyExitRange = 1});
    claw.stop();
    //chassis.moveToPoint(11, 19, 1500, {.forwards = false, .minSpeed = 15, .earlyExitRange = 2});
    chassis.moveToPoint(23.5, 25.5, 1500, {.forwards = false, .minSpeed = 25, .earlyExitRange = 2});
    chassis.waitUntil(28);
    claw.intake(); // grab the last pin
    pros::delay(150);
    cascade_bringup::stop();
    cascade_bringup::moveToHeight(25.5);
    chassis.turnToPoint(22.5, 0, 750, {.forwards = false, .pidSelector = 2});
    chassis.moveToPoint(22.5, 5, 1850, {.forwards = false, .minSpeed = 40});
    pros::delay(1250);
    cascade_bringup::returnToBottom6V();
    claw.outtake(); // goal 3: score the last pin
    pros::delay(150);
     // goal 3: score the last pin
    /*chassis.moveToPoint(24, 3, 1100, {.forwards = false, .minSpeed = 45, .pidSelector = 1});
    pros::delay(900);
    cascade_bringup::stop();
    cascade_bringup::lowerToHeight(19); // lower target: holds 18
    pros::delay(200);
    claw.outtake(); // goal 3: score the last pin
    */
     // <- closes the block you commented out above ("move away, drop the lift..."). Delete this line and that /* together.
}

// The previous Solo AWP draft (old claw and old lift calls, does not compile on
// the rebuilt robot). Switched off; kept only so nothing typed is lost.
#if 0
void soloAwpOldDraft() {
    motiontest::asyncMotions(true); // moves return at once; delays/claw/lift after a move run DURING it
    startPose(6, -15, 180);
    distanceOdom.syncToPods();
    chassis.moveToPoint(22, -1, 850, {.forwards = false, .minSpeed = 20, .pidSelector = 1});
    cascade_bringup::moveToHeight(8.5);
    pros::delay(500);
    cascade_bringup::stop();
    cascade_bringup::moveToHeight(5.5);
    pros::delay(200);
    //manualClaw.open();
    pros::delay(200);
    // score preload
    // move away, lower for the first pin-cone pickup
    chassis.moveToPoint(11, -8, 1500, {.minSpeed = 45, .earlyExitRange = 2});
    cascade_bringup::stop();
    pros::delay(100);
    cascade_bringup::startMoveToHeight(2.75);
    // backward to the first pin cone combo, swing onto it, grab
    chassis.turnToPoint(14.5, -11.5, 1500, {.forwards = false, .minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(14.5, -11.5, 1400, {.forwards = false, .minSpeed = 35, .earlyExitRange = 2});
    chassis.swingToHeading(0, DriveSide::LEFT, 750, {.minSpeed = 70, .earlyExitRange = 5});
    chassis.waitUntilDone();
    manualClaw.close();
    cascade_bringup::stop();
    pros::delay(100);
    cascade_bringup::startMoveToHeight(12.5);
    //chassis.turnToPoint(12, -8, 1500, {.minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(10, -5, 1500, {.minSpeed = 55, .earlyExitRange = 4, .pidSelector = 1});
    // backward to the first goal again, score the combo
    chassis.turnToPoint(20, 0, 1500, {.forwards = false, .minSpeed = 25, .earlyExitRange = 3, .pidSelector = 1});
    chassis.moveToPoint(20, 0, 800, {.forwards = false, .minSpeed = 30});
    //chassis.moveToPoint(21, -1, 1500, {.forwards = false, .maxSpeed = 80, .minSpeed = 35, .earlyExitRange = 2, .pidSelector = 1});
    cascade_bringup::stop();
    pros::delay(300);
    cascade_bringup::startMoveToHeight(7);
    pros::delay(300);
    manualClaw.open(); // score the combo
    pros::delay(200);
    cascade_bringup::stop();
    // cross to the other side, lower for the second pickup
    //chassis.turnToPoint(-12, -7, 1500, {.minSpeed = 25, .earlyExitRange = 2});
    chassis.moveToPoint(5, -5, 1500, {.minSpeed = 120, .earlyExitRange = 5, .pidSelector = 1});
    chassis.moveToPoint(-12, -9, 1500, {.minSpeed = 40, .earlyExitRange = 4, .pidSelector = 1});
    cascade_bringup::startMoveToHeight(2.75);
    // backward to the second pin cone combo, swing onto it, grab
    chassis.turnToPoint(-17.5, -13, 1500, {.forwards = false, .direction = AngularDirection::CW_CLOCKWISE, .minSpeed = 10, .earlyExitRange = 3});
    chassis.moveToPoint(-17.5, -13, 1400, {.forwards = false, .minSpeed = 25, .earlyExitRange = 2});
    chassis.swingToHeading(0, DriveSide::RIGHT, 700, {.minSpeed = 70, .earlyExitRange = 5});
    chassis.waitUntilDone();
    //wallReset(); // ~80 ms: back sensor south wall (Y), left sensor west wall (X)
    manualClaw.close(); // grab the combo
    cascade_bringup::stop();
    pros::delay(150);
    cascade_bringup::startMoveToHeight(16); // raise for the goal
    chassis.moveToPoint(-8, -1, 1500, {.minSpeed = 40, .earlyExitRange = 3, .pidSelector = 1});
    // backward to the second goal, score the combo
    chassis.turnToPoint(-19, 0, 1500, {.forwards = false, .minSpeed = 5, .earlyExitRange = 2, .pidSelector = 1});
    chassis.moveToPoint(-19, 0, 900, {.forwards = false, .minSpeed = 30, .earlyExitRange = 2});
    //chassis.moveToPoint(-12.5, -8.5, 1500, {.minSpeed = 60, .earlyExitRange = 3, .pidSelector = 1});
    // backward to the second goal, score the combo
   // chassis.turnToPoint(-20, -2, 1500, {.forwards = false, .minSpeed = 10, .earlyExitRange = 3, .pidSelector = 1});
    //chassis.moveToPoint(-20, -2, 300, {.forwards = false, .minSpeed = 65, .earlyExitRange = 2});
    pros::delay(600);
    cascade_bringup::stop();
    cascade_bringup::startMoveToHeight(8);
    // wallReset(); // Distance reset temporarily disabled.
    pros::delay(225);
    manualClaw.open(); // score the combo
    pros::delay(100);
    cascade_bringup::stop();  
    chassis.moveToPoint(-7, -3, 1500, {.minSpeed = 40, .earlyExitRange = 2});
    cascade_bringup::startMoveToHeight(3);
    chassis.turnToPoint(23.5, 25.5, 1500, {.forwards = false, .minSpeed = 15, .earlyExitRange = 2});
    //chassis.moveToPoint(11, 19, 1500, {.forwards = false, .minSpeed = 15, .earlyExitRange = 2});
    chassis.moveToPoint(23.5, 25.5, 1500, {.forwards = false, .maxSpeed = 50});
    chassis.waitUntil(29);
    manualClaw.close();
    pros::delay(150);
    cascade_bringup::stop();
    cascade_bringup::startMoveToHeight(18);
    //chassis.turnToPoint(-20, 21, 1500, {.forwards = false, .minSpeed = 20, .earlyExitRange = 2});
    chassis.moveToPoint(24, 3, 1500, {.forwards = false, .minSpeed = 35, .pidSelector = 1});
    pros::delay(1100);
    cascade_bringup::stop();
    cascade_bringup::startMoveToHeight(13);
    pros::delay(200);
    manualClaw.open();

    /*chassis.moveToPoint(5, -5, 1500, {.minSpeed = 120, .earlyExitRange = 5});
    chassis.moveToPoint(-12, -9, 1500, {.minSpeed = 40, .earlyExitRange = 4, .pidSelector = 1});
    cascade_bringup::startMoveToHeight(3);
    // backward to the second pin cone combo, swing onto it, grab
    chassis.turnToPoint(-17.5, -13, 1500, {.forwards = false, .direction = AngularDirection::CW_CLOCKWISE, .minSpeed = 10, .earlyExitRange = 3});
    chassis.moveToPoint(-17.5, -13, 1400, {.forwards = false, .minSpeed = 25, .earlyExitRange = 2});
    chassis.swingToHeading(0, DriveSide::RIGHT, 650, {.minSpeed = 60, .earlyExitRange = 5});
    chassis.waitUntilDone();
    //wallReset(); // ~80 ms: back sensor south wall (Y), left sensor west wall (X)
    manualClaw.close(); // grab the combo
    cascade_bringup::stop();
    pros::delay(100);
    cascade_bringup::startMoveToHeight(16); // raise for the goal
    chassis.moveToPoint(-8, 1, 1500, {.minSpeed = 30, .earlyExitRange = 2, .pidSelector = 1});
    // backward to the second goal, score the combo
    chassis.turnToPoint(-18, 1, 1500, {.forwards = false, .minSpeed = 10, .earlyExitRange = 3, .pidSelector = 1});
    chassis.moveToPoint(-18, 1, 550, {.forwards = false, .minSpeed = 30, .earlyExitRange = 2});
    //chassis.moveToPoint(-12.5, -8.5, 1500, {.minSpeed = 60, .earlyExitRange = 3, .pidSelector = 1});
    // backward to the second goal, score the combo
   // chassis.turnToPoint(-20, -2, 1500, {.forwards = false, .minSpeed = 10, .earlyExitRange = 3, .pidSelector = 1});
    //chassis.moveToPoint(-20, -2, 300, {.forwards = false, .minSpeed = 65, .earlyExitRange = 2});
    cascade_bringup::stop();
    cascade_bringup::startMoveToHeight(8);
    // wallReset(); // Distance reset temporarily disabled.
    pros::delay(225);
    manualClaw.open(); // score the combo
    pros::delay(75);
    cascade_bringup::stop();
    chassis.moveToPoint(-7, -3, 1500, {.minSpeed = 40, .earlyExitRange = 2});
    cascade_bringup::startMoveToHeight(3);
    chassis.turnToPoint(19.25, 22.25, 1500, {.forwards = false, .minSpeed = 15, .earlyExitRange = 2});
    //chassis.moveToPoint(11, 19, 1500, {.forwards = false, .minSpeed = 15, .earlyExitRange = 2});
    chassis.moveToPoint(19.25, 22.25, 1500, {.forwards = false, .maxSpeed = 70, .minSpeed = 5, .earlyExitRange = 2});
    manualClaw.close();
    pros::delay(150);
    cascade_bringup::stop();
    cascade_bringup::startMoveToHeight(18);
    //chassis.turnToPoint(-20, 21, 1500, {.forwards = false, .minSpeed = 20, .earlyExitRange = 2});
    chassis.moveToPoint(24, 6, 1500, {.forwards = false, .minSpeed = 35, .pidSelector = 1});
    pros::delay(200);
    cascade_bringup::stop();
    cascade_bringup::startMoveToHeight(13);
    manualClaw.open();

/*
    // Example of the new one-call wall reset (replaces resetPositionLeft/
    // Right/Front x Always x Skills). Use whenever near-stationary with walls
    // in view — e.g. right after backing into a Loader:
    // wallloc::resetFromWalls();
    // or only specific sensors:
    // wallloc::resetFromWalls(wallloc::maskOf(cfg::DS_BACK) | wallloc::maskOf(cfg::DS_LEFT));

    // TODO(route): score preload -> 7+ pins your side -> spread across 3 goals
    // TODO(route): END CLEAR OF THE PERIMETER (SC8c) — finish with an inward
    // move, e.g.: chassis.moveToPoint(<x>, <y>, 800, {.minSpeed = 40});
    */
}
#endif

void twoPinStack() {
    motiontest::asyncMotions(true); // Queue drive moves so route delays and lift requests can overlap them.
    startPose(7.8, -14.5, 215);
    distanceOdom.syncToPods();
    cascade_bringup::moveToHeight(8.5);
    pros::delay(300);
    chassis.moveToPoint(22, -1, 850, {.forwards = false, .minSpeed = 15});
    pros::delay(500);
    cascade_bringup::stop();
    cascade_bringup::moveToHeight(5.5);
    pros::delay(200);
    pros::delay(200);
    // score preload
    // move away, lower for the first pin-cone pickup
    chassis.moveToPoint(11, -8, 1500, {.minSpeed = 45, .earlyExitRange = 2});
    cascade_bringup::stop();
    pros::delay(100);
    cascade_bringup::moveToHeight(2.75);
    // backward to the first pin cone combo, swing onto it, grab
    chassis.turnToPoint(14.5, -11.5, 1500, {.forwards = false, .minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(14.5, -11.5, 1400, {.forwards = false, .minSpeed = 35, .earlyExitRange = 2});
    chassis.swingToHeading(0, DriveSide::LEFT, 750, {.minSpeed = 70, .earlyExitRange = 5});
    chassis.waitUntilDone();
    cascade_bringup::stop();
    pros::delay(100);
    cascade_bringup::moveToHeight(12.5);
    //chassis.moveToPoint(17, -8, 1500, {.maxSpeed = 60, .minSpeed = 5, .earlyExitRange = 1, .pidSelector = 1});
    chassis.moveToPoint(10, -2, 1500, {.minSpeed = 45, .earlyExitRange = 3, .pidSelector = 1});
    // backward to the first goal again, score the combo
    chassis.turnToPoint(20, 0, 1500, {.forwards = false, .minSpeed = 25, .earlyExitRange = 3, .pidSelector = 1});
    chassis.moveToPoint(20, 0, 600, {.forwards = false, .minSpeed = 30});
    cascade_bringup::stop();
    pros::delay(300);
    cascade_bringup::moveToHeight(7);
    pros::delay(300);
    pros::delay(200);
    cascade_bringup::stop();
}

void leftQual() {
    if (!routeReady()) return;
    startPose(0, 0, 0); // TODO(route)
    //distanceOdom.syncToPods();
    chassis.moveToPoint(0, 48, 1500);
}

void rightQual() {
    startPose(0, 0, 0); // TODO(route)
    distanceOdom.syncToPods();
}

// ---------------------------------------------------------------------------
// skills — 60 s autonomous, GPS strip installed, all goals start empty (RSC4)
// ---------------------------------------------------------------------------

void skills() {
    startPose(0, 0, 0); // TODO(route): legal start in the red-station quadrant (RSC2a)
    distanceOdom.syncToPods(); 
    // TODO(route): match loads come only through red Loaders (RSC2d)
}

// ---------------------------------------------------------------------------
// Run the match opener on the same worker/odometry instance, then restore
// Skills' synchronous motion calls. Never reseed to a nominal endpoint: the
// actual final X/Y/heading (and tracking-pod state) carry into Skills.
bool runFourPinSkillsOpener() {
    if (!motiontest::allowed()) return false;
    fourPinStack();
    const bool finished = motiontest::waitForScriptMotions();
    motiontest::asyncMotions(false);
    return finished && motiontest::allowed();
}

// Four Pin first, then the existing Skills targets and per-motion settings.
void progSkills() {
    motiontest::asyncMotions(true); // moves return at once; delays/claw/lift after a move run DURING it
    startPose(5.5, -15, 180);
    distanceOdom.syncToPods();
    auto& claw = superstructure.claw();
    //claw.intake(); // intaking from the very first instant: grips the preload

    // Toggle first. It shares a motor with the lift, so it must finish before
    // the first lift request, and nothing drives until it reports a match.
    const auto toggled = superstructure.activeToggle().alignToAlliance(SOLO_AWP_TOGGLE_TIMEOUT_MS);
    if (toggled != robot::subsystems::ActiveToggle::Result::Matched) {
        std::printf("SOLO AWP: toggle not matched (result %d)%s\n", int(toggled),
                    SOLO_AWP_REQUIRE_TOGGLE ? ", route not started" : ", continuing");
        if (SOLO_AWP_REQUIRE_TOGGLE) { claw.stop(); return; }
    }
    if (!motiontest::allowed()) return;

    // back into the first goal, raise, let go of the preload
    chassis.moveToPoint(22, -1, 1200, {.forwards = false, .minSpeed = 45, .pidSelector = 1});
    cascade_bringup::moveToHeight(14);
    pros::delay(900);
    cascade_bringup::stop();
    cascade_bringup::lowerToHeight(9.5); // lower target: moveToHeight only raises, so the lift holds 8.5
    pros::delay(250);
    claw.outtake(); // goal 1: release the preload
    pros::delay(150);
    // move away, drop the lift for the first pin-cone pickup
    chassis.moveToPoint(11, -8, 1500, {.minSpeed = 45, .earlyExitRange = 2});
    cascade_bringup::stop();
    pros::delay(100);
    cascade_bringup::returnToBottom();
    claw.intakeOverride(); // jaws pulling in before it reaches the pin
    // backward to the first pin cone combo, swing onto it, grab
    chassis.turnToPoint(14.75, -11.25, 1500, {.forwards = false, .minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(14.75, -11.25, 1400, {.forwards = false, .minSpeed = 35, .earlyExitRange = 2});
    chassis.swingToHeading(0, DriveSide::LEFT, 700, {.minSpeed = 90, .earlyExitRange = 5});
    chassis.waitUntilDone();
    claw.intakeOverride(); // grab at a full 12 V, no drop to 3 V
    cascade_bringup::stop();
    pros::delay(100);
    cascade_bringup::moveToHeight(17.5);
    //chassis.turnToPoint(12, -8, 1500, {.minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(35, -10, 1500, {.minSpeed = 55, .earlyExitRange = 4, .pidSelector = 1});
    // backward to the first goal again, score the combo
    chassis.turnToPoint(26, -2, 1500, {.forwards = false, .minSpeed = 30, .earlyExitRange = 3, .pidSelector = 1});
    chassis.moveToPoint(26, -2, 950, {.forwards = false, .minSpeed = 40});
    //chassis.moveToPoint(21, -1, 1500, {.forwards = false, .maxSpeed = 80, .minSpeed = 35, .earlyExitRange = 2, .pidSelector = 1});
    pros::delay(550);
    cascade_bringup::stop();
    cascade_bringup::lowerToHeight(11); // lower target: holds 12.5
    pros::delay(200);
    claw.outtake(); // goal 1 again: score the combo
    pros::delay(200);
    cascade_bringup::stop();
    // cross to the other side, drop the lift for the second pickup
    //chassis.turnToPoint(-12, -7, 1500, {.minSpeed = 25, .earlyExitRange = 2});
    chassis.moveToPoint(39, -9, 1500, {.minSpeed = 40, .earlyExitRange = 5, .pidSelector = 1});
    //chassis.moveToPoint(-12, -9, 1500, {.minSpeed = 40, .earlyExitRange = 4, .pidSelector = 1});
    cascade_bringup::returnToBottom(); // was height 2.75
    // backward to the second pin cone combo, swing onto it, grab
    chassis.turnToPoint(45, 0, 1500, {.forwards = false, .direction = AngularDirection::CW_CLOCKWISE, .minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(45, 0, 1400, {.forwards = false, .minSpeed = 20, .earlyExitRange = 1});
    pros::delay(300);
    claw.intakeOverride(); // grab the combo at a full 12 V
    chassis.moveToPoint(26, 1.5, 1750, {.forwards = false, .minSpeed = 25, .pidSelector = 1});
    cascade_bringup::stop();
    cascade_bringup::moveToHeight(23); // raise for the goal
    pros::delay(1400);
    cascade_bringup::stop();
    cascade_bringup::returnToBottom();  // raise for the goal
    pros::delay(200);
    claw.outtake(); // goal 2: score the combo
    pros::delay(500);
    //if (!runFourPinSkillsOpener()) return;
    // ----------------------------------
    // FIRST GOAL CYCLE 5:  
    // ----------------------------------
    //move to docking position
    chassis.moveToPoint(58.5, 0, 1300, {.forwards = true});
    //move into matchloader
    chassis.turnToPoint(58.5, -11.5, 1000, {.forwards = false});
    chassis.moveToPoint(58.5, -11.5, 1300, {.forwards = false, .minSpeed = 30, .earlyExitRange = 2});
    superstructure.claw().intakeOverride();
    pros::delay(500);
    // move backwards to docking position
    chassis.moveToPoint(58.5, 0, 1100, {.forwards = true});
    cascade_bringup::stop();
    cascade_bringup::moveToHeight(32); // raise to score
    // move towards alliance goal
    chassis.turnToPoint(28, 0, 1000, {.forwards = false});
    chassis.moveToPoint(28, 0, 1500, {.forwards = false, .maxSpeed = 60, .pidSelector = 1});
    pros::delay(500);
    cascade_bringup::stop();
    cascade_bringup::returnToBottom6V();
    pros::delay(750);
    superstructure.claw().outtake();
    // --------------------------------------------
    // CYCLE 1
     // --------------------------------------------
    cascade_bringup::stop();
    cascade_bringup::returnToBottom6V();
    // move to docking point
    chassis.moveToPoint(58, 0, 1500, {.forwards = true, .maxSpeed = 60});
    //move into matchloader
    chassis.turnToPoint(58, -11.5, 1000, {.forwards = false});
    superstructure.claw().intakeOverride();
    chassis.moveToPoint(58, -11.5, 1300, {.forwards = false, .minSpeed = 30, .earlyExitRange = 2});
    pros::delay(500);
    // move away towards goal
    chassis.moveToPoint(58, 0, 1200, {.forwards = true});
    cascade_bringup::stop();
    cascade_bringup::moveToHeight(12.5);
    // move to other alliance goal
    chassis.turnToPoint(46, 24, 1000, {.forwards = false, .maxSpeed = 60, .pidSelector = 2});
    chassis.moveToPoint(46, 24, 1000, {.forwards = false, .maxSpeed = 60});
    cascade_bringup::stop();
    cascade_bringup::returnToBottom6V();
    superstructure.claw().outtake();
    pros::delay(500);
    // --------------------------------------------
    // CYCLE 2
    // --------------------------------------------
    // move to docking point
    chassis.moveToPoint(58, 0, 1300, {.forwards = true});
    //move into matchloader
    chassis.turnToPoint(58, -11.5, 1300, {.forwards = false, .pidSelector = 2});
    superstructure.claw().intakeOverride();
    chassis.moveToPoint(58, -11.5, 1300, {.forwards = false, .minSpeed = 30, .earlyExitRange = 2});
    pros::delay(500);
    // move away towards goal
    chassis.moveToPoint(58, 0, 1200, {.forwards = true});
    cascade_bringup::stop();
    cascade_bringup::moveToHeight(20);
    // move to other alliance goal
    chassis.turnToPoint(46, 24, 1000, {.forwards = false, .pidSelector = 2});
    chassis.moveToPoint(46, 24, 1000, {.forwards = false, .maxSpeed = 60});
    cascade_bringup::stop();
    cascade_bringup::returnToBottom6V();
    pros::delay(500);
    superstructure.claw().outtake();
    // --------------------------------------------
    // CYCLE 3
    // --------------------------------------------
    // move to docking point
    chassis.moveToPoint(58, 0, 1300, {.forwards = true});
    //move into matchloader
    chassis.turnToPoint(58, -11.5, 1300, {.forwards = false, .pidSelector = 2});
    superstructure.claw().intakeOverride();
    chassis.moveToPoint(58, -11.5, 1300, {.forwards = false, .minSpeed = 30, .earlyExitRange = 2});
    pros::delay(500);
    // move away towards goal
    chassis.moveToPoint(58, 0, 1200, {.forwards = true});
    cascade_bringup::stop();
    cascade_bringup::moveToHeight(25.5);
    // move to other alliance goal
    chassis.turnToPoint(46, 24, 1000, {.forwards = false, .maxSpeed = 60, .pidSelector = 2});
    chassis.moveToPoint(46, 24, 1000, {.forwards = false, .maxSpeed = 60});
    cascade_bringup::stop();
    cascade_bringup::returnToBottom6V();
    pros::delay(500);
    superstructure.claw().outtake();
    // --------------------------------------------
    // CYCLE 4
    // --------------------------------------------
    // move to docking point
    chassis.moveToPoint(58, 0, 1300, {.forwards = true});
    //move into matchloader
    chassis.turnToPoint(58, -11.5, 1300, {.forwards = false, .pidSelector = 2});
    superstructure.claw().intakeOverride();
    chassis.moveToPoint(58, -11.5, 1300, {.forwards = false, .minSpeed = 30, .earlyExitRange = 2});
    pros::delay(500);
    // move away towards goal
    chassis.moveToPoint(58, 0, 1200, {.forwards = true});
    cascade_bringup::stop();
    cascade_bringup::moveToHeight(32);
    // move to other alliance goal
    chassis.turnToPoint(46, 24, 1000, {.forwards = false, .maxSpeed = 60, .pidSelector = 2});
    chassis.moveToPoint(46, 24, 1000, {.forwards = false, .maxSpeed = 60, .minSpeed = 30, .earlyExitRange = 2});
    cascade_bringup::stop();
    cascade_bringup::returnToBottom6V();
    pros::delay(500);
    superstructure.claw().outtake();
    // --------------------------------------------
    // CYCLE 5
    // --------------------------------------------
    // move to docking point
    chassis.moveToPoint(58, 0, 1300, {.forwards = true});
    //move into matchloader
    chassis.turnToPoint(58, -11.5, 1300, {.forwards = false, .pidSelector = 2});
    superstructure.claw().intakeOverride();
    chassis.moveToPoint(58, -11.5, 1300, {.forwards = false, .minSpeed = 30, .earlyExitRange = 2});
    pros::delay(500);
    // move away towards goal
    chassis.moveToPoint(58, 0, 1200, {.forwards = true});
    cascade_bringup::stop();
    cascade_bringup::moveToHeight(38.5);
    // move to other alliance goal
    chassis.turnToPoint(46, 24, 1000, {.forwards = false, .maxSpeed = 60, .pidSelector = 2});
    chassis.moveToPoint(46, 24, 1000, {.forwards = false, .maxSpeed = 60, .minSpeed = 30, .earlyExitRange = 2});
    cascade_bringup::stop();
    cascade_bringup::returnToBottom6V();
    pros::delay(500);
    superstructure.claw().outtake();

    // Center goal approach.
    chassis.moveToPoint(60.5, -5, 1500, {.forwards = true, .minSpeed = 25, .earlyExitRange = 1});
    chassis.turnToPoint(24, 24, 1500, {.forwards = false, .minSpeed = 25, .earlyExitRange = 1});
    chassis.moveToPoint(24, 24, 1500, {.forwards = false, .minSpeed = 25, .earlyExitRange = 1});
    chassis.moveToPoint(24, 48, 1000, {.forwards = false, .minSpeed = 25, .earlyExitRange = 1});
    chassis.turnToPoint(63, 48, 1500, {.forwards = true, .minSpeed = 25, .earlyExitRange = 1});
    chassis.moveToPoint(63, 48, 1500, {.forwards = true, .minSpeed = 25, .earlyExitRange = 1});
    superstructure.activeToggle().alignToAlliance(1500);
    chassis.moveToPoint(0, 44, 2000, {.forwards = false, .maxSpeed = 70, .minSpeed = 20, .earlyExitRange = 1, .pidSelector = 1});
}

// test / tuning routines
// ---------------------------------------------------------------------------

void turn135() {
    if (!routeReady()) return;
    motiontest::MotionRequest step{1, "Turn 135 CW", motiontest::Kind::Turn, {0, 0, 135}, 5000};
    step.pidSelector = 2; // Existing angular135 preset.
    step.minSpeed = 20;
    step.earlyExitRange = 1;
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

/**
 * Pod offset measurement: spin one full turn clockwise in place (two 180s) and
 * work each offset out from that pod's raw travel: offset = -travel / angle.
 * The result lands on the RESULTS tab and on USB. See robot/pod_spin.hpp for
 * why this does not cancel over 360 the way the X/Y pose does.
 */
void podOffsetSpin() {
    if (!routeReady()) return;
    const pod_spin::Sample before = robot::podSample();
    motiontest::MotionRequest steps[2]{
        {1, "Spin to 180 CW", motiontest::Kind::Turn, {0, 0, 180}, 5000},
        {2, "Spin to 360 CW", motiontest::Kind::Turn, {0, 0, 0}, 5000}};
    for (auto& step : steps) {
        step.pidSelector = 3; // angular180 preset, as Turn 180 CW
        step.direction = 1; // clockwise both times: one continuous full turn
    }
    motiontest::runSequence("Pod Offset Spin", {0, 0, 0}, steps, 2, motiontest::TimeoutPolicy::Continue);
    // runSequence returns after its own coast-down pause; whatever angle was
    // actually turned is what gets used, so an early stop still gives a number.
    const pod_spin::Result result = pod_spin::solve(before, robot::podSample());
    ui::reportPodSpin(result);
    if (result.valid)
        std::printf("POD SPIN %.1f deg: vertical %+.3f in, horizontal %+.3f in (config %+.2f, %+.2f)\n", result.turnedDeg,
                    result.verticalOffset, result.horizontalOffset, cfg::VERTICAL_POD_OFFSET, cfg::HORIZONTAL_POD_OFFSET);
    else std::printf("POD SPIN no result: turned %.1f deg\n", result.turnedDeg);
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
 * the USB line at the end: pods vs distance odometry.
 *
 * Drives a 36" square twice — enough turning to accumulate real odom error —
 * then returns to start, where physical truth is easy to measure. The final
 * snapshot freezes both estimates for writing down.
 */
void compareDrive() {
    startPose(0, -24, 0); // TODO(test): set to the real staged pose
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
    // final estimates on USB (the COMPARE tab was removed from the brain UI)
    const auto pods = chassis.getPose(), dist = distanceOdom.getPose();
    std::printf("COMPARE pods (%.1f, %.1f, %.0f)  dist (%.1f, %.1f, %.0f)\n", pods.x, pods.y, pods.theta,
                dist.x, dist.y, dist.theta);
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

// Jerry.io (9): field-centered coordinates; forward-facing, 6-inch lookahead.
// The first nonzero path segment supplies the startup direction, not CSV speed.
void purePursuitBenchmark() {
    if (!motiontest::allowed()) return;
    startPose(-53, -60.5, 90);
    // reduce heading error from docking point
    chassis.turnToHeading(45, 1250);
    // curve around 2nd alliance goal
    chassis.follow(pure_pursuit_benchmark_txt, 15, 4000, true);
    // turn to goal
    chassis.turnToPoint(0, -8, 1000, {.forwards = false});
    // hit toggle
    chassis.moveToPoint(0, -8, 1500, {.forwards = false});
}

void autonNone() {}

namespace {
void cascadeBreakaway() {
    if (robot::fieldAutonomousEnabled()) cascade_bringup::runBreakawayTest();
}
}

// ---------------------------------------------------------------------------
// selector registry — order = button order on the SELECT tab
// ---------------------------------------------------------------------------

const AutonRoutine AUTON_LIST[] = {
    {"None", autonNone, false},
    {"Turn 135 CW", turn135, false, false, true}, // runs its own motiontest sequence
    {"Forward 48", forward48, false}, // runs its own motiontest sequence
    {"Turn 90 CW", turn90, false, false, true}, // runs its own motiontest sequence
    {"Turn 180 CW", turn180, false, false, true}, // runs its own motiontest sequence
    {"Elims Opener", elims},
    {"Solo AWP", soloAWP},
    {"Left Qual", leftQual},
    {"Right Qual", rightQual},
    {"Skills", skills},
    {"Compare Drive", compareDrive},
    {"Drive Diag", driveDiag, false}, // open-loop setDrive; no chassis motions
    {"Swing Benchmark", swingBenchmark},
    {"Prog Skills", progSkills, true}, // Separate worker-owned copy; existing indices stay unchanged.
    {"Four Pin", fourPinStack},
    {"Two Pin", twoPinStack},
    {"Pure Pursuit Benchmark", purePursuitBenchmark, true},
    {"Cascade Breakaway", cascadeBreakaway, false, true},
    {"Pod Offset Spin", podOffsetSpin, false, false, true}, // calibration benchmark, appended: indices above unchanged
    {"Solo AWP 2", soloAWP2},
};

const int AUTON_COUNT = sizeof(AUTON_LIST) / sizeof(AUTON_LIST[0]);

int autonIndexByName(const char* name) {
    for (int i = 0; i < AUTON_COUNT; i++)
        if (name && std::strcmp(AUTON_LIST[i].name, name) == 0) return i;
    return 0;
}
int defaultAutonIndex() { return autonIndexByName(DEFAULT_AUTON_NAME); }

void cancelRoutine() {
    robot::setCalibrationRun(false); // disabled / driver entry: provisional odometry never drives
    motiontest::cancel();
    routeActive.store(false);
    routeFault.store(true);
}

void runRoutine(int index) {
    // Only autonomous() (field) or the SELECT-tab test run reach here.
    if (!robot::autonomousEnabled()) return;
    if (index < 0 || index >= AUTON_COUNT) return;
    if (AUTON_LIST[index].fieldOnlyLiftTest && !robot::fieldAutonomousEnabled()) return;
    cascade_bringup::stop();
    motiontest::clearHook(); motiontest::clearTimed(); // nothing stale from a previous run
    routeFault.store(false);
    routeActive.store(index != 0);
    const AutonRoutine& routine = AUTON_LIST[index];
    robot::setCalibrationRun(routine.calibrationBenchmark); // only the in-place turn benchmarks
    if (routine.worker) {
        // Chassis motions only drive the robot from the motion worker, so
        // every direct-call route goes through runAuton. The seed is log
        // metadata only (the route, or ZERO, decides the real start pose).
        const lemlib::Pose start = chassis.getPose();
        motiontest::runAuton(routine.name, {start.x, start.y, start.theta}, routine.run);
    } else {
        routine.run();
    }
    motiontest::clearHook(); motiontest::clearTimed(); // a route that ends early leaves nothing armed
    robot::setCalibrationRun(false);
    routeActive.store(false);
    ui::clearSetupPose(); // a ZERO is good for one run
}
