#include "autons.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <atomic>

#include "main.h"
#include "pros/rtos.hpp"
#include "robot/distance_odom.hpp"
#include "subsystems/cascade.hpp"
#include "robot/superstructure.hpp"
#include "robot/screen_ui.hpp"
#include "robot/telemetry.hpp"
#include "robot/motion_runner.hpp"
#include "robot/auton_geometry.hpp"
#include "robot/wall_localizer.hpp"
#include "lemlib/chassis/odom.hpp"

ASSET(pure_pursuit_benchmark_txt);
ASSET(prog_skills_pursuit_txt);
ASSET(skills_pursuit_depart_txt);
ASSET(skills_pursuit_score_txt);
ASSET(skills_pursuit_return_txt);

namespace {
std::atomic<bool> routeActive {false}, routeFault {false};

/** Seed the start pose, unless ZERO was pressed on the SELECT tab: then the
 * pose tracked while the robot was pushed out of the jig is kept instead. */
void startPose(float x, float y, float theta) {
    if (ui::setupPoseArmed()) return;
    chassis.setPose(x, y, theta);
}

// Apply a known Y in route-frame inches. Use between drive motions.
[[maybe_unused]] void resetY(float yIn) {
    if (!std::isfinite(yIn) || !motiontest::allowed()) return;
    const auto pose = chassis.getPose();
    if (!std::isfinite(pose.x) || !std::isfinite(pose.theta)) return;
    chassis.setPose(pose.x, yIn, pose.theta);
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

// X-only correction from the right sensor. Call stopped at the calibrated east
// dock; elsewhere the general wall-map gate applies. Pass 0 for field-centered routes.
[[maybe_unused]] bool resetXFromRight(float fieldYOffsetIn = ROUTE_FRAME_Y_OFFSET,
                                      bool clearWallVerified = false) {
    if (!motiontest::allowed() || !std::isfinite(fieldYOffsetIn)) return false;
    const auto before = chassis.getPose();
    if (!std::isfinite(before.x) || !std::isfinite(before.y) || !std::isfinite(before.theta)) return false;

    constexpr auto right = cfg::DS_RIGHT;
    wallloc::ResetReport report;
    report.sensorMask = wallloc::maskOf(right);
    auto& observation = report.observations[right];
    const float fieldY = before.y + fieldYOffsetIn;
    auto* sensor = robot::distanceSensor(right);
    observation = wallloc::observeRightDockX(sensor, before.x, fieldY, before.theta, ROUTE_RESET_MAX_INCIDENCE);
    if (observation.status == wallloc::Status::OffField) {
        observation = wallloc::observeMean(cfg::DISTANCE_SENSORS[right], sensor,
                                           before.x, fieldY, before.theta,
                                           ROUTE_RESET_MAX_INCIDENCE, 5, 20, clearWallVerified);
    }
    if (!motiontest::allowed()) return false;
    const auto current = chassis.getPose();
    const bool applied = observation.ok() && observation.isX && std::isfinite(observation.value) &&
                         std::isfinite(current.x) && std::isfinite(current.y) && std::isfinite(current.theta);
    const float x = applied ? observation.value : current.x;
    if (applied) chassis.setPose(x, current.y, current.theta);
    ui::reportDistanceReset(report, current.x, current.y, x, current.y, applied, false, false, false);
    if (applied) std::printf("RIGHT RESET mean %.2f in | X %.2f -> %.2f\n", observation.measured, current.x, x);
    else std::printf("RIGHT RESET skipped: %s\n",
                     observation.ok() ? "not an X-wall fix" : wallloc::statusLabel(observation.status));
    return applied;
}

// Y-only correction from the back sensor. Call stopped at the calibrated
// south-wall dock. An unconfigured or rejected reading leaves odometry alone.
[[maybe_unused]] bool resetYFromBack(float fieldYOffsetIn = ROUTE_FRAME_Y_OFFSET) {
    if (!motiontest::allowed() || !std::isfinite(fieldYOffsetIn)) return false;
    const auto before = chassis.getPose();
    if (!std::isfinite(before.x) || !std::isfinite(before.y) || !std::isfinite(before.theta)) return false;

    constexpr auto back = cfg::DS_BACK;
    wallloc::ResetReport report;
    report.sensorMask = wallloc::maskOf(back);
    auto& observation = report.observations[back];
    observation = wallloc::observeBackDockY(robot::distanceSensor(back), before.x, before.y + fieldYOffsetIn,
                                           before.theta, ROUTE_RESET_MAX_INCIDENCE);
    if (!motiontest::allowed()) return false;
    const auto current = chassis.getPose();
    const bool applied = observation.ok() && !observation.isX && std::isfinite(observation.value) &&
                         std::isfinite(current.x) && std::isfinite(current.y) && std::isfinite(current.theta);
    const float y = applied ? observation.value - fieldYOffsetIn : current.y;
    if (applied) chassis.setPose(current.x, y, current.theta);
    ui::reportDistanceReset(report, current.x, current.y, current.x, y, false, applied, false, false);
    if (applied) std::printf("BACK RESET mean %.2f in | Y %.2f -> %.2f\n", observation.measured, current.y, y);
    else std::printf("BACK RESET skipped: %s\n",
                     observation.ok() ? "not a Y-wall fix" : wallloc::statusLabel(observation.status));
    return applied;
}

// Y-only correction from the front sensor off the south wall. Call stopped at
// a start that faces the south wall. An unconfigured or rejected reading, or
// one more than WALL_RESET_MAX_CORRECTION from the current Y, leaves odometry alone.
[[maybe_unused]] bool resetYFromFront(float fieldYOffsetIn = ROUTE_FRAME_Y_OFFSET) {
    if (!motiontest::allowed() || !std::isfinite(fieldYOffsetIn)) return false;
    const auto before = chassis.getPose();
    if (!std::isfinite(before.x) || !std::isfinite(before.y) || !std::isfinite(before.theta)) return false;

    constexpr auto front = cfg::DS_FRONT;
    wallloc::ResetReport report;
    report.sensorMask = wallloc::maskOf(front);
    auto& observation = report.observations[front];
    observation = wallloc::observeFrontStartY(robot::distanceSensor(front), before.x, before.y + fieldYOffsetIn,
                                             before.theta, ROUTE_RESET_MAX_INCIDENCE);
    if (!motiontest::allowed()) return false;
    const auto current = chassis.getPose();
    const bool measured = observation.ok() && !observation.isX && std::isfinite(observation.value) &&
                          std::isfinite(current.x) && std::isfinite(current.y) && std::isfinite(current.theta);
    const float measuredY = measured ? observation.value - fieldYOffsetIn : current.y;
    const bool jump = measured && std::fabs(measuredY - current.y) > WALL_RESET_MAX_CORRECTION;
    const bool applied = measured && !jump;
    const float y = applied ? measuredY : current.y;
    if (applied) chassis.setPose(current.x, y, current.theta);
    ui::reportDistanceReset(report, current.x, current.y, current.x, y, false, applied, false, jump);
    if (applied) std::printf("FRONT RESET mean %.2f in | Y %.2f -> %.2f\n", observation.measured, current.y, y);
    else if (jump) std::printf("FRONT RESET skipped: Y %.2f is more than %.0f in from %.2f\n", measuredY,
                               WALL_RESET_MAX_CORRECTION, current.y);
    else std::printf("FRONT RESET skipped: %s\n",
                     observation.ok() ? "not a Y-wall fix" : wallloc::statusLabel(observation.status));
    return applied;
}

// Y-only correction from the right sensor. Call stopped, with the robot's right
// side facing the south or north wall (heading near 90 or 270). An unconfigured
// or rejected reading, or one more than WALL_RESET_MAX_CORRECTION from the
// current Y, leaves odometry alone.
[[maybe_unused]] bool resetYFromRight(float fieldYOffsetIn = ROUTE_FRAME_Y_OFFSET) {
    if (!motiontest::allowed() || !std::isfinite(fieldYOffsetIn)) return false;
    const auto before = chassis.getPose();
    if (!std::isfinite(before.x) || !std::isfinite(before.y) || !std::isfinite(before.theta)) return false;

    constexpr auto right = cfg::DS_RIGHT;
    wallloc::ResetReport report;
    report.sensorMask = wallloc::maskOf(right);
    auto& observation = report.observations[right];
    observation = wallloc::observeRightWallY(robot::distanceSensor(right), before.x, before.y + fieldYOffsetIn,
                                            before.theta, ROUTE_RESET_MAX_INCIDENCE);
    if (!motiontest::allowed()) return false;
    const auto current = chassis.getPose();
    const bool measured = observation.ok() && !observation.isX && std::isfinite(observation.value) &&
                          std::isfinite(current.x) && std::isfinite(current.y) && std::isfinite(current.theta);
    const float measuredY = measured ? observation.value - fieldYOffsetIn : current.y;
    const bool jump = measured && std::fabs(measuredY - current.y) > WALL_RESET_MAX_CORRECTION;
    const bool applied = measured && !jump;
    const float y = applied ? measuredY : current.y;
    if (applied) chassis.setPose(current.x, y, current.theta);
    ui::reportDistanceReset(report, current.x, current.y, current.x, y, false, applied, false, jump);
    if (applied) std::printf("RIGHT Y RESET mean %.2f in | Y %.2f -> %.2f\n", observation.measured, current.y, y);
    else if (jump) std::printf("RIGHT Y RESET skipped: Y %.2f is more than %.0f in from %.2f\n", measuredY,
                               WALL_RESET_MAX_CORRECTION, current.y);
    else std::printf("RIGHT Y RESET skipped: %s\n",
                     observation.ok() ? "not a Y-wall fix" : wallloc::statusLabel(observation.status));
    return applied;
}

// Y-only correction from the left sensor. Call stopped, with the robot's left
// side facing the south or north wall (heading near 270 or 90). An unconfigured
// sensor (LEFT is port 0 until it is wired), a rejected reading, or one more than
// WALL_RESET_MAX_CORRECTION from the current Y, leaves odometry alone.
[[maybe_unused]] bool resetYFromLeft(float fieldYOffsetIn = ROUTE_FRAME_Y_OFFSET) {
    if (!motiontest::allowed() || !std::isfinite(fieldYOffsetIn)) return false;
    const auto before = chassis.getPose();
    if (!std::isfinite(before.x) || !std::isfinite(before.y) || !std::isfinite(before.theta)) return false;

    constexpr auto left = cfg::DS_LEFT;
    wallloc::ResetReport report;
    report.sensorMask = wallloc::maskOf(left);
    auto& observation = report.observations[left];
    observation = wallloc::observeLeftWallY(robot::distanceSensor(left), before.x, before.y + fieldYOffsetIn,
                                           before.theta, ROUTE_RESET_MAX_INCIDENCE);
    if (!motiontest::allowed()) return false;
    const auto current = chassis.getPose();
    const bool measured = observation.ok() && !observation.isX && std::isfinite(observation.value) &&
                          std::isfinite(current.x) && std::isfinite(current.y) && std::isfinite(current.theta);
    const float measuredY = measured ? observation.value - fieldYOffsetIn : current.y;
    const bool jump = measured && std::fabs(measuredY - current.y) > WALL_RESET_MAX_CORRECTION;
    const bool applied = measured && !jump;
    const float y = applied ? measuredY : current.y;
    if (applied) chassis.setPose(current.x, y, current.theta);
    ui::reportDistanceReset(report, current.x, current.y, current.x, y, false, applied, false, jump);
    if (applied) std::printf("LEFT Y RESET mean %.2f in | Y %.2f -> %.2f\n", observation.measured, current.y, y);
    else if (jump) std::printf("LEFT Y RESET skipped: Y %.2f is more than %.0f in from %.2f\n", measuredY,
                               WALL_RESET_MAX_CORRECTION, current.y);
    else std::printf("LEFT Y RESET skipped: %s\n",
                     observation.ok() ? "not a Y-wall fix" : wallloc::statusLabel(observation.status));
    return applied;
}

// resetAll(): one call that corrects X and Y from every distance sensor that
// has a clean view of a wall. Call it while the robot is STOPPED. Takes about
// 40 ms: 3 readings 20 ms apart, all sensors read together.
//
// Heading correction: each reading is ray-cast from the sensor at the robot's
// real heading, so a crooked robot is handled: coordinate = wall - reading x
// cos(angle off square) - the sensor's mount offset turned by the heading.
// Heading itself is never changed (that stays the IMU's job).
//
// Safety guards: any one failing leaves that axis (or everything) untouched.
//   - sensor's own checks: range, confidence, toggle / loader / goal in the beam
//   - beam more than ROUTE_RESET_MAX_INCIDENCE (30 deg) off square to the wall
//   - a majority of the 3 readings must be clean and hit the same wall
//   - a reading more than WALL_RESET_MAX_CORRECTION (6 in) from the current pose is dropped
//   - two sensors on one axis more than RESET_ALL_MAX_DISAGREEMENT apart: axis skipped
//   - robot moved or turned while sampling: nothing applied
// Returns how many axes were corrected (0, 1 or 2).
constexpr float RESET_ALL_MAX_DISAGREEMENT = 2; // in
constexpr float RESET_ALL_MAX_MOVE = 0.75f; // in, during the sample window
constexpr float RESET_ALL_MAX_TURN = 2; // deg, during the sample window
constexpr int RESET_ALL_SAMPLES = 3;
constexpr int RESET_ALL_PERIOD_MS = 20;
[[maybe_unused]] int resetAll(float fieldYOffsetIn = ROUTE_FRAME_Y_OFFSET) {
    if (!motiontest::allowed() || !std::isfinite(fieldYOffsetIn)) return 0;
    const auto before = chassis.getPose();
    if (!std::isfinite(before.x) || !std::isfinite(before.y) || !std::isfinite(before.theta)) return 0;

    wallloc::ResetReport report;
    wallloc::observeAllWalls(before.x, before.y + fieldYOffsetIn, before.theta, ROUTE_RESET_MAX_INCIDENCE,
                             report, RESET_ALL_SAMPLES, RESET_ALL_PERIOD_MS);
    if (!motiontest::allowed()) return 0;
    const auto current = chassis.getPose();
    if (!std::isfinite(current.x) || !std::isfinite(current.y) || !std::isfinite(current.theta)) return 0;
    const float movedIn = std::hypot(current.x - before.x, current.y - before.y);
    const float turnedDeg = std::fabs(std::remainder(current.theta - before.theta, 360.0f));
    const bool moving = movedIn > RESET_ALL_MAX_MOVE || turnedDeg > RESET_ALL_MAX_TURN;

    // Per axis ([0] = x, [1] = y): drop far-off readings, then fuse the rest by
    // inverse variance if they agree with each other.
    const float pose[2] = {current.x, current.y};
    float sumW[2] = {0, 0}, sumWV[2] = {0, 0}, lo[2] = {1e9f, 1e9f}, hi[2] = {-1e9f, -1e9f};
    bool jump[2] = {false, false};
    char why[112] = "";
    for (int i = 0; i < cfg::DS_COUNT; i++) {
        if (!(report.sensorMask & wallloc::maskOf(i))) continue;
        const wallloc::Observation& o = report.observations[i];
        const size_t used = std::strlen(why);
        if (!o.ok() || !std::isfinite(o.value) || !(o.sigma > 0)) {
            std::snprintf(why + used, sizeof(why) - used, " %s=%s", cfg::DISTANCE_SENSOR_NAMES[i],
                          wallloc::statusLabel(o.ok() ? wallloc::Status::NoReading : o.status));
            continue;
        }
        const int axis = o.isX ? 0 : 1;
        const float value = o.isX ? o.value : o.value - fieldYOffsetIn; // back to the route frame
        const bool far = std::fabs(value - pose[axis]) > WALL_RESET_MAX_CORRECTION;
        std::snprintf(why + used, sizeof(why) - used, " %s:%c=%.1f%s", cfg::DISTANCE_SENSOR_NAMES[i],
                      o.isX ? 'x' : 'y', value, far ? "(far)" : "");
        if (far) {
            jump[axis] = true;
            continue;
        }
        const float w = 1.0f / (o.sigma * o.sigma);
        sumW[axis] += w;
        sumWV[axis] += w * value;
        lo[axis] = std::min(lo[axis], value);
        hi[axis] = std::max(hi[axis], value);
    }
    bool use[2], reject[2];
    float fixed[2];
    for (int axis = 0; axis < 2; axis++) {
        const bool any = sumW[axis] > 0;
        const bool disagree = any && hi[axis] - lo[axis] > RESET_ALL_MAX_DISAGREEMENT;
        use[axis] = any && !disagree && !moving;
        reject[axis] = disagree || (!any && jump[axis]);
        fixed[axis] = use[axis] ? sumWV[axis] / sumW[axis] : pose[axis];
    }
    if (use[0] || use[1]) chassis.setPose(fixed[0], fixed[1], current.theta);
    ui::reportDistanceReset(report, current.x, current.y, fixed[0], fixed[1], use[0], use[1], reject[0], reject[1]);
    const int axes = int(use[0]) + int(use[1]);
    if (moving) std::printf("RESET ALL skipped: robot moved %.1f in / %.1f deg while reading |%s\n", movedIn, turnedDeg, why);
    else std::printf("RESET ALL %d axis: X %.2f -> %.2f%s  Y %.2f -> %.2f%s |%s\n", axes, current.x, fixed[0],
                     use[0] ? "" : reject[0] ? " (rejected)" : " (no view)", current.y, fixed[1],
                     use[1] ? "" : reject[1] ? " (rejected)" : " (no view)", why);
    return axes;
}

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
    auto& cascade = superstructure.cascade();
    if (!motiontest::allowed()) return; // Enabled autonomous worker only.
    startPose(-6.55, -14, 139.32); // ZERO on the SELECT tab overrides this
    if (!waitAuton(550)) return; // elims waits through waitAuton so a disable stops the route
    cascade.stop();
    cascade.moveToHeight(9); // raise preload while driving
    chassis.moveToPoint(-6, -10, 1000, {.forwards = false, .minSpeed = 40, .earlyExitRange = 2});
    // backward to the first goal, score preload
    chassis.turnToPoint(-20, -2, 500, {.forwards = false, .minSpeed = 10, .earlyExitRange = 3});
    chassis.moveToPoint(-20, -2, 650, {.forwards = false, .minSpeed = 40, .earlyExitRange = 2});
    cascade.stop();
    cascade.moveToHeight(5);
    if (!waitAuton(300)) return;
    if (!motiontest::allowed()) return;
    if (!waitAuton(150)) return; // score preload
    // move away, lower for the first pin-cone pickup
    chassis.moveToPoint(-12, -4, 1000, {.minSpeed = 30, .earlyExitRange = 2});
    cascade.stop();
    cascade.moveToHeight(3);
    // backward to the first pin cone combo, swing onto it, grab
    chassis.turnToPoint(-16.5, -11, 500, {.forwards = false, .minSpeed = 10, .earlyExitRange = 3});
    chassis.moveToPoint(-16.5, -11, 1000, {.forwards = false, .minSpeed = 25, .earlyExitRange = 2});
    chassis.swingToHeading(0, DriveSide::RIGHT, 650, {.minSpeed = 80});
    cascade.stop();
    cascade.moveToHeight(14);
    chassis.moveToPoint(-12.5, -8.5, 1500, {.minSpeed = 50, .earlyExitRange = 3, .pidSelector = 1});
    // backward to the first goal again, score the combo
    chassis.turnToPoint(-20, -2, 1500, {.forwards = false, .minSpeed = 10, .earlyExitRange = 3, .pidSelector = 1});
    chassis.moveToPoint(-20, -2, 650, {.forwards = false, .minSpeed = 50, .earlyExitRange = 2});
    cascade.stop();
    cascade.moveToHeight(7);
    if (!waitAuton(500)) return;
    if (!motiontest::allowed()) return;
    cascade.stop();
    // cross to the other side, lower for the second pickup
    chassis.moveToPoint(8, -4, 1500, {.minSpeed = 30, .earlyExitRange = 2, .pidSelector = 1});
    cascade.moveToHeight(3);
    // backward to the second pin cone combo, swing onto it, grab
    chassis.turnToPoint(16.5, -11, 500, {.forwards = false, .minSpeed = 10, .earlyExitRange = 3, .pidSelector = 3});
    chassis.moveToPoint(16.5, -11, 1400, {.forwards = false, .minSpeed = 25, .earlyExitRange = 2});
    chassis.swingToHeading(0, DriveSide::LEFT, 650, {.minSpeed = 80});
    cascade.stop();
    cascade.moveToHeight(8); // raise for the goal
    chassis.moveToPoint(12.5, -8.5, 1000, {.minSpeed = 50, .earlyExitRange = 2, .pidSelector = 1});
    // backward to the alliance goal, score the combo
    chassis.turnToPoint(-38, -12, 500, {.forwards = false, .minSpeed = 10, .earlyExitRange = 3});
    chassis.moveToPoint(-38, -12, 1000, {.forwards = false, .minSpeed = 40, .earlyExitRange = 2, .pidSelector = 0});
    cascade.moveToHeight(22); // raise for the goal
    // move to alliance goal
    chassis.turnToPoint(-24, 0, 750, {.forwards = false, .maxSpeed = 50, .minSpeed = 10, .earlyExitRange = 2});
    chassis.moveToPoint(-24, 0, 600, {.forwards = false, .minSpeed = 40, .earlyExitRange = 2});
    cascade.stop();
    cascade.moveToHeight(8);
    if (!waitAuton(450)) return;
    if (!motiontest::allowed()) return;
    cascade.stop();
    //chassis.moveToPoint(-48, 48, 2000, {.forwards = true, .minSpeed = 127, .earlyExitRange = 4, .pidSelector = 1});
}

void swingBenchmark() {
    if (!motiontest::allowed()) return;
    chassis.setPose(0, 0, 90); // Repeatable 120-degree swing to 180.
    chassis.swingToHeading(180, lemlib::DriveSide::RIGHT, 1500, {.direction = lemlib::AngularDirection::CW_CLOCKWISE, .maxSpeed = 127}, false);
}

// Start gate shared by Four Pin and Solo AWP. The robot only drives once the
// colour sensor has confirmed the toggle shows our alliance colour (RED/BLUE on
// the SELECT tab).
// true  = no match (timeout, sensor or motor fault) means the route does not start.
// false = wait for the toggle, then run the route whatever the result.
constexpr bool SOLO_AWP_REQUIRE_TOGGLE = true;
constexpr uint32_t SOLO_AWP_TOGGLE_TIMEOUT_MS = 2500; // alignToAlliance allows up to 10000

// Four Pin: a copy of the opening of Prog Skills (through the second goal),
// plus the front-sensor Y reset right after the start pose is seeded.
void fourPinStack() {
    auto& cascade = superstructure.cascade();
    motiontest::asyncMotions(true); // moves return at once; delays/claw/lift after a move run DURING it
    startPose(5.625, -15.5, 180);
    //startPose(58.5, -13, 0);
    // Y from the front distance sensor (P1) off the south wall, before anything
    // moves. A missing or rejected reading, or one more than 6 in from the
    // seeded Y, leaves the pose alone.
    distanceOdom.syncToPods();
    auto& claw = superstructure.claw();
    constexpr robot::subsystems::ClawCloseOptions skillsGrip{.fullVoltage = true};
    claw.close(skillsGrip);
    //claw.close(); // intaking from the very first instant: grips the preload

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
    chassis.moveToPoint(16.625, -3.5, 1200, {.forwards = false, .minSpeed = 45, .pidSelector = 1});
    cascade.moveToHeight(13);
    chassis.waitUntil(19);
    cascade.stop();
    cascade.lowerToHeight(8.5); // lower target: moveToHeight only raises, so the lift holds 8.5
    pros::delay(250);
    claw.open(); // goal 1: release the preload
    pros::delay(200);
    // move away, drop the lift for the first pin-cone pickup
    chassis.moveToPoint(12, -7, 1500, {.minSpeed = 45, .earlyExitRange = 1});
    cascade.stop();
    pros::delay(100);
    cascade.returnToBottom();
    claw.matchload(); // jaws pulling in before it reaches the pin
    // backward to the first pin cone combo, swing onto it, grab
    chassis.turnToPoint(14.5, -11.5, 1500, {.forwards = false, .minSpeed = 30, .earlyExitRange = 3});
    chassis.moveToPoint(14.5, -11.5, 1400, {.forwards = false, .minSpeed = 35, .earlyExitRange = 2});
    chassis.swingToHeading(0, DriveSide::LEFT, 700, {.minSpeed = 90, .earlyExitRange = 5});
    chassis.waitUntilDone();
    wallReset();
    claw.close(skillsGrip); // grip the pin
    cascade.stop();
    pros::delay(100);
    cascade.moveToHeight(17.5);
    //chassis.turnToPoint(12, -8, 1500, {.minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(35, -10, 1500, {.minSpeed = 25, .earlyExitRange = 4, .pidSelector = 1});
    // backward to the first goal again, score the combo
    chassis.turnToPoint(26, -2, 1500, {.forwards = false, .minSpeed = 30, .earlyExitRange = 3, .pidSelector = 1});
    chassis.moveToPoint(26, -2, 900, {.forwards = false, .minSpeed = 40});
    //chassis.moveToPoint(21, -1, 1500, {.forwards = false, .maxSpeed = 80, .minSpeed = 35, .earlyExitRange = 2, .pidSelector = 1});
    pros::delay(500);
    cascade.stop();
    cascade.lowerToHeight(11); // lower target: holds 12.5
    pros::delay(200);
    claw.open(); // goal 1 again: score the combo
    pros::delay(200);
    cascade.stop();
    // cross to the other side, drop the lift for the second pickup
    //chassis.turnToPoint(-12, -7, 1500, {.minSpeed = 25, .earlyExitRange = 2});
    chassis.moveToPoint(39, -9, 1500, {.minSpeed = 40, .earlyExitRange = 2, .pidSelector = 1});
    //chassis.moveToPoint(-12, -9, 1500, {.minSpeed = 40, .earlyExitRange = 4, .pidSelector = 1});
    cascade.returnToBottom4V();
    claw.open();
    // backward to the second pin cone combo, swing onto it, grab
    chassis.turnToPoint(48, 0, 1500, {.forwards = false, .direction = AngularDirection::CW_CLOCKWISE, .minSpeed = 20, .earlyExitRange = 1});
    chassis.moveToPoint(48, 0, 1400, {.forwards = false, .minSpeed = 20, .earlyExitRange = 1});
    pros::delay(250);
    claw.close(skillsGrip); // grip the combo
    chassis.moveToPoint(26, 1, 1650, {.forwards = false, .minSpeed = 25, .pidSelector = 1});
    cascade.stop();
    cascade.moveToHeight(24); // raise for the goal
    pros::delay(1300);
    cascade.stop();
    cascade.returnToBottom4V();
    pros::delay(200);
    claw.open(); // goal 2: score the combo
    resetYFromRight();
     pros::delay(150);
    chassis.moveToPoint(36, 0, 1500, {.minSpeed = 25, .earlyExitRange = 2});
    pros::delay(50);
    claw.stop();
    chassis.turnToPoint(22.5, 24, 1500, {.forwards = false, .minSpeed = 15, .earlyExitRange = 1, .pidSelector = 1});
    //chassis.moveToPoint(18.5, 19.25, 2000, {.forwards = false, .maxSpeed = 45, .minSpeed = 10, .earlyExitRange = 1});
    chassis.moveToPoint(22.5, 24, 2000, {.forwards = false, .maxSpeed = 60, .minSpeed = 15, .earlyExitRange = 1});
    chassis.waitUntil(18);
    claw.close(skillsGrip); // jaws pulling in before it reaches the pin
    pros::delay(500);
    chassis.moveToPoint(22.5, 2, 2000, {.forwards = false, .maxSpeed = 60, .minSpeed = 15, .earlyExitRange = 1, .pidSelector = 1});
    cascade.moveToHeight(31);
    pros::delay(1300);
    cascade.returnToBottom4V();
    pros::delay(200);
    claw.open();
    cascade.returnToBottom6V();
    chassis.moveToPoint(22.5, 24, 2000, {.forwards = true, .maxSpeed = 60, .minSpeed = 35, .earlyExitRange = 1});
}

// The Four Pin that was here before 2026-12-23, kept for reference; not on the selector.
void fourPinStackPrevious() {
    auto& cascade = superstructure.cascade();
    motiontest::asyncMotions(true); // moves return at once; delays/claw/lift after a move run DURING it
    startPose(5.5, -15, 180);
    distanceOdom.syncToPods();
    auto& claw = superstructure.claw();
    //claw.close({.liftAssist = false}); // intaking from the very first instant: grips the preload

    // Toggle first. It shares a motor with the lift, so it must finish before
    // the first lift request, and nothing drives until it reports a match.
    const auto toggled = superstructure.activeToggle().alignToAlliance(SOLO_AWP_TOGGLE_TIMEOUT_MS);
    if (toggled != robot::subsystems::ActiveToggle::Result::Matched) {
        std::printf("FOUR PIN: toggle not matched (result %d)%s\n", int(toggled),
                    SOLO_AWP_REQUIRE_TOGGLE ? ", route not started" : ", continuing");
        if (SOLO_AWP_REQUIRE_TOGGLE) { claw.stop(); return; }
    }
    if (!motiontest::allowed()) return;

    // back into the first goal, raise, let go of the preload
    chassis.moveToPoint(22, -1, 1200, {.forwards = false, .minSpeed = 45, .pidSelector = 1});
    cascade.moveToHeight(14);
    pros::delay(900);
    cascade.stop();
    cascade.lowerToHeight(9.5); // lower target: moveToHeight only raises, so the lift holds 8.5
    pros::delay(250);
    claw.open(); // goal 1: release the preload
    pros::delay(150);
    // move away, drop the lift for the first pin-cone pickup
    chassis.moveToPoint(11, -8, 1500, {.minSpeed = 45, .earlyExitRange = 2});
    cascade.stop();
    pros::delay(100);
    cascade.returnToBottom();
    claw.close({.liftAssist = false}); // jaws pulling in before it reaches the pin
    // backward to the first pin cone combo, swing onto it, grab
    chassis.turnToPoint(15, -11.25, 1500, {.forwards = false, .minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(15, -11.25, 1400, {.forwards = false, .minSpeed = 35, .earlyExitRange = 2});
    chassis.swingToHeading(0, DriveSide::LEFT, 650, {.minSpeed = 90, .earlyExitRange = 5});
    chassis.waitUntilDone();
    claw.close({.liftAssist = false}); // Grip with the motorized claw's current limit.
    cascade.stop();
    pros::delay(50);
    cascade.moveToHeight(18.5);
    //chassis.turnToPoint(12, -8, 1500, {.minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(10, -5, 1500, {.minSpeed = 55, .earlyExitRange = 4, .pidSelector = 1});
    // backward to the first goal again, score the combo
    chassis.turnToPoint(20, 0, 1500, {.forwards = false, .minSpeed = 30, .earlyExitRange = 3, .pidSelector = 1});
    chassis.moveToPoint(20, 0, 700, {.forwards = false, .minSpeed = 35});
    cascade.stop();
    pros::delay(300);
    cascade.returnToBottom();
    pros::delay(200);
    claw.open(); // goal 1: release the combos
    pros::delay(200);
    cascade.stop();
    chassis.moveToPoint(10, 0, 1500, {.minSpeed = 25, .earlyExitRange = 2});
    pros::delay(50);
    claw.stop();
    chassis.turnToPoint(23, 23, 1500, {.forwards = false, .minSpeed = 15, .earlyExitRange = 1, .pidSelector = 1});
    //chassis.moveToPoint(18.5, 19.25, 2000, {.forwards = false, .maxSpeed = 45, .minSpeed = 10, .earlyExitRange = 1});
    chassis.moveToPoint(23, 23, 2000, {.forwards = false, .minSpeed = 25, .earlyExitRange = 1});
    chassis.waitUntil(21);
    claw.close({.liftAssist = false}); // jaws pulling in before it reaches the pin
    cascade.stop();
    //chassis.moveToPoint(23, 23, 1500, {.forwards = false, .minSpeed = 30, .earlyExitRange = 1});
    pros::delay(100);
    cascade.moveToHeight(24);
    //chassis.turnToPoint(24.5, 3, 1500, {.forwards = false, .maxSpeed = 60, .minSpeed = 20, .earlyExitRange = 1});
    chassis.moveToPoint(24.5, 3, 1350, {.forwards = false, .minSpeed = 40, .pidSelector = 1});
    cascade.stop();
    pros::delay(900);
    cascade.lowerToHeight(19);
    pros::delay(300);
    claw.open(); // goal 1: release the combos
    pros::delay(250);
    cascade.stop();
    chassis.moveToPoint(24, 14, 1200, {.minSpeed = 30, .earlyExitRange = 2});
    chassis.turnToPoint(41, 4.5, 1500, {.forwards = false, .minSpeed = 10, .earlyExitRange = 1, .pidSelector = 1});
    cascade.returnToBottom();
    chassis.moveToPoint(41, 4.5, 2000, {.forwards = false, .maxSpeed = 45, .minSpeed = 10, .earlyExitRange = 1});
    chassis.waitUntil(21.5);
    cascade.stop();
    chassis.moveToPoint(47.75, 0, 2000, {.forwards = false, .minSpeed = 35, .earlyExitRange = 1});
    //chassis.moveToPoint(46.5, -0.5, 1500, {.forwards = false, .minSpeed = 30, .earlyExitRange = 1});
    pros::delay(200);
    cascade.moveToHeight(30);
    chassis.turnToPoint(27, -0.5, 1500, {.forwards = false, .minSpeed = 10, .earlyExitRange = 3, .pidSelector = 2});
    chassis.moveToPoint(27, -0.5, 1200, {.forwards = false, .minSpeed = 30});
    pros::delay(600);
    cascade.stop();
    cascade.lowerToHeight(24);
    pros::delay(200);
    claw.open(); // goal 1: release the combos
    pros::delay(200);
}

// Rebuilt-robot calls used here:
//   claw.close() / claw.open()   motorized jaw: grip / release
//   cascade.moveToHeight(h)      lift up to h; use lowerToHeight(h) to lower partway
//   cascade.returnToBottom()     lower all the way for pickup
void soloAWP() {
    auto& cascade = superstructure.cascade();
    motiontest::asyncMotions(true); // moves return at once; delays/claw/lift after a move run DURING it
    startPose(5.625, -15.5, 180);
    //startPose(58.5, -13, 0);
    // Y from the front distance sensor (P1) off the south wall, before anything
    // moves. A missing or rejected reading, or one more than 6 in from the
    // seeded Y, leaves the pose alone.
    distanceOdom.syncToPods();
    auto& claw = superstructure.claw();
    constexpr robot::subsystems::ClawCloseOptions skillsGrip{.fullVoltage = true};
    claw.close(skillsGrip);
    //claw.close(); // intaking from the very first instant: grips the preload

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
    chassis.moveToPoint(16.625, -3.5, 1200, {.forwards = false, .minSpeed = 45, .pidSelector = 1});
    cascade.moveToHeight(13);
    chassis.waitUntil(19);
    cascade.stop();
    cascade.lowerToHeight(8.5); // lower target: moveToHeight only raises, so the lift holds 8.5
    pros::delay(250);
    claw.open(); // goal 1: release the preload
    pros::delay(200);
    // move away, drop the lift for the first pin-cone pickup
    chassis.moveToPoint(12, -7, 1500, {.minSpeed = 45, .earlyExitRange = 1});
    cascade.stop();
    pros::delay(100);
    cascade.returnToBottom();
    claw.matchload(); // jaws pulling in before it reaches the pin
    // backward to the first pin cone combo, swing onto it, grab
    chassis.turnToPoint(14.5, -11.5, 1500, {.forwards = false, .minSpeed = 30, .earlyExitRange = 3});
    chassis.moveToPoint(14.5, -11.5, 1400, {.forwards = false, .minSpeed = 35, .earlyExitRange = 2});
    chassis.swingToHeading(0, DriveSide::LEFT, 700, {.minSpeed = 90, .earlyExitRange = 5});
    chassis.waitUntilDone();
    wallReset();
    claw.close(skillsGrip); // grip the pin
    cascade.stop();
    pros::delay(100);
    cascade.moveToHeight(17.5);
    //chassis.turnToPoint(12, -8, 1500, {.minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(35, -10, 1500, {.minSpeed = 25, .earlyExitRange = 4, .pidSelector = 1});
    // backward to the first goal again, score the combo
    chassis.turnToPoint(26, -2, 1500, {.forwards = false, .minSpeed = 30, .earlyExitRange = 3, .pidSelector = 1});
    chassis.moveToPoint(26, -2, 900, {.forwards = false, .minSpeed = 40});
    //chassis.moveToPoint(21, -1, 1500, {.forwards = false, .maxSpeed = 80, .minSpeed = 35, .earlyExitRange = 2, .pidSelector = 1});
    pros::delay(500);
    cascade.stop();
    cascade.lowerToHeight(11); // lower target: holds 12.5
    pros::delay(200);
    claw.open(); // goal 1 again: score the combo
    pros::delay(200);
    cascade.stop();
    // cross to the other side, drop the lift for the second pickup
    //chassis.turnToPoint(-12, -7, 1500, {.minSpeed = 25, .earlyExitRange = 2});
    chassis.moveToPoint(39, -9, 1500, {.minSpeed = 40, .earlyExitRange = 2, .pidSelector = 1});
    //chassis.moveToPoint(-12, -9, 1500, {.minSpeed = 40, .earlyExitRange = 4, .pidSelector = 1});
    cascade.returnToBottom4V();
    claw.open();
    // backward to the second pin cone combo, swing onto it, grab
    chassis.turnToPoint(48, 0, 1500, {.forwards = false, .direction = AngularDirection::CW_CLOCKWISE, .minSpeed = 20, .earlyExitRange = 1});
    chassis.moveToPoint(48, 0, 1400, {.forwards = false, .minSpeed = 20, .earlyExitRange = 1});
    pros::delay(250);
    claw.close(skillsGrip); // grip the combo
    chassis.moveToPoint(26, 1, 1650, {.forwards = false, .minSpeed = 25, .pidSelector = 1});
    cascade.stop();
    cascade.moveToHeight(24); // raise for the goal
    pros::delay(1300);
    cascade.stop();
    cascade.returnToBottom4V();
    pros::delay(200);
    claw.open(); // goal 2: score the combo
    resetYFromRight();
     pros::delay(150);
    chassis.moveToPoint(36, 0, 1500, {.minSpeed = 25, .earlyExitRange = 2});
    pros::delay(50);
    claw.stop();
    chassis.turnToPoint(22.5, 24, 1500, {.forwards = false, .minSpeed = 15, .earlyExitRange = 1, .pidSelector = 1});
    //chassis.moveToPoint(18.5, 19.25, 2000, {.forwards = false, .maxSpeed = 45, .minSpeed = 10, .earlyExitRange = 1});
    chassis.moveToPoint(22.5, 24, 2000, {.forwards = false, .maxSpeed = 60, .minSpeed = 15, .earlyExitRange = 1});
    chassis.waitUntil(18);
    claw.close(skillsGrip); // jaws pulling in before it reaches the pin
    pros::delay(500);
    chassis.moveToPoint(-22, 1, 2500, {.forwards = false, .maxSpeed = 80, .minSpeed = 30, .earlyExitRange = 1, .pidSelector = 1});
    cascade.moveToHeight(20);
    chassis.waitUntil(56);
    cascade.returnToBottom4V();
    pros::delay(200);
    claw.open();

    // back into the first goal, raise, let go of the preload
   /* chassis.moveToPoint(22, -1, 1200, {.forwards = false, .minSpeed = 45, .pidSelector = 1});
    cascade.moveToHeight(14);
    pros::delay(900);
    cascade.stop();
    cascade.lowerToHeight(9.5); // lower target: moveToHeight only raises, so the lift holds 8.5
    pros::delay(250);
    claw.open(); // goal 1: release the preload
    pros::delay(150);
    // move away, drop the lift for the first pin-cone pickup
    chassis.moveToPoint(11, -8, 1500, {.minSpeed = 45, .earlyExitRange = 2});
    cascade.stop();
    pros::delay(100);
    cascade.returnToBottom();
    claw.close({.liftAssist = false}); // jaws pulling in before it reaches the pin
    // backward to the first pin cone combo, swing onto it, grab
    chassis.turnToPoint(15, -11.25, 1500, {.forwards = false, .minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(15, -11.25, 1400, {.forwards = false, .minSpeed = 35, .earlyExitRange = 2});
    chassis.swingToHeading(0, DriveSide::LEFT, 650, {.minSpeed = 90, .earlyExitRange = 5});
    chassis.waitUntilDone();
    claw.close({.liftAssist = false}); // Grip with the motorized claw's current limit.
    cascade.stop();
    pros::delay(50);
    cascade.moveToHeight(17.5);
    //chassis.turnToPoint(12, -8, 1500, {.minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(35, -10, 1500, {.minSpeed = 55, .earlyExitRange = 4, .pidSelector = 1});
    // backward to the first goal again, score the combo
    chassis.turnToPoint(26, -2, 1500, {.forwards = false, .minSpeed = 30, .earlyExitRange = 3, .pidSelector = 1});
    chassis.moveToPoint(26, -2, 850, {.forwards = false, .minSpeed = 45});
    //chassis.moveToPoint(21, -1, 1500, {.forwards = false, .maxSpeed = 80, .minSpeed = 35, .earlyExitRange = 2, .pidSelector = 1});
    pros::delay(500);
    cascade.stop();
    cascade.lowerToHeight(11); // lower target: holds 12.5
    pros::delay(200);
    claw.open(); // goal 1 again: score the combo
    pros::delay(150);
    cascade.stop();
    // cross to the other side, drop the lift for the second pickup
    //chassis.turnToPoint(-12, -7, 1500, {.minSpeed = 25, .earlyExitRange = 2});
    chassis.moveToPoint(39, -9, 1500, {.minSpeed = 40, .earlyExitRange = 5, .pidSelector = 1});
    //chassis.moveToPoint(-12, -9, 1500, {.minSpeed = 40, .earlyExitRange = 4, .pidSelector = 1});
    cascade.returnToBottom(); // was height 2.75
    // backward to the second pin cone combo, swing onto it, grab
    chassis.turnToPoint(45, 0, 1500, {.forwards = false, .direction = AngularDirection::CW_CLOCKWISE, .minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(45, 0, 1400, {.forwards = false, .minSpeed = 30, .earlyExitRange = 1});
    pros::delay(250);
    claw.close({.liftAssist = false}); // Grip with the motorized claw's current limit.
    chassis.moveToPoint(26, 1.5, 1550, {.forwards = false, .minSpeed = 40, .pidSelector = 1});
    cascade.stop();
    cascade.moveToHeight(23); // raise for the goal
    pros::delay(1200);
    cascade.stop();
    cascade.returnToBottom();  // raise for the goal
    pros::delay(200);
    claw.open(); // goal 2: score the combo
    pros::delay(150);
    chassis.moveToPoint(40, 1.5, 1500, {.minSpeed = 20, .earlyExitRange = 2});
    pros::delay(50);
    //cascade.stop();
    //cascade.returnToBottom(); // was height 3
    claw.stop();
    // TEST: normal turn gains here (was .pidSelector = 1, the hotter short-turn gains)
    chassis.turnToPoint(23, 22.5, 1500, {.forwards = false, .minSpeed = 15, .earlyExitRange = 2, .pidSelector = 1});
    chassis.moveToPoint(23, 22.5, 1500, {.forwards = false, .minSpeed = 20, .earlyExitRange = 1});
    chassis.waitUntil(22);
    claw.close({.liftAssist = false}); // Grip with the motorized claw's current limit.
    //chassis.turnToPoint(42, 69, 1500, {.forwards = false, .minSpeed = 20, .earlyExitRange = 2});
    chassis.moveToPoint(42, 69, 1850, {.forwards = false, .minSpeed = 40, .pidSelector = 1});
    pros::delay(150);
    cascade.stop();
    cascade.moveToHeight(20); // raise for the goal
    pros::delay(1500);
    cascade.returnToBottom(); // lift comes down during the drive: same state the first toggle ran in
    pros::delay(200);
    claw.open(); // goal 3: score the last pin
    pros::delay(150);
    chassis.moveToPoint(43, 52, 1300, {.minSpeed = 60, .earlyExitRange = 4, .pidSelector = 1});
    cascade.returnToBottom(); // lift comes down during the drive: same state the first toggle ran in
    chassis.moveToPoint(68, 52, 1400, {.minSpeed = 70, .pidSelector = 1});
    pros::delay(400);
    claw.stop(); // the pin is released; do not hold the jaws open at 12 V for the rest of the run

    // SECOND TOGGLE. alignToAlliance() is the call that spins it. Re-checking
    // `toggled` only re-reads the first toggle's result and moves nothing.
    // It needs the robot parked with the colour sensor right at the toggle,
    // and the lift idle because the toggle borrows a lift motor. So: finish
    // driving, finish lowering, then align.
    chassis.waitUntilDone();
    cascade.waitForHeight();
    cascade.stop();
    pros::delay(20);
    if (!motiontest::allowed()) return;
    const auto toggledEnd = superstructure.activeToggle().alignToAlliance(SOLO_AWP_TOGGLE_TIMEOUT_MS);
    // result: 2 matched, 3 timed out (sensor never saw the target colour), 5 busy (lift still moving),
    //         6 sensor fault, 7 motor fault. The brain's TOGGLE tab shows the live colour and state.
    std::printf("SOLO AWP: second toggle %s (result %d)\n",
                toggledEnd == robot::subsystems::ActiveToggle::Result::Matched ? "matched" : "NOT matched", int(toggledEnd));

    
    chassis.moveToPoint(-8, 0, 1500, {.minSpeed = 45, .earlyExitRange = 3, .pidSelector = 1});
    cascade.stop();
    cascade.moveToHeight(20); // raise for the goal
    // backward to the second goal, score the combo
    chassis.turnToPoint(-19, 0, 1500, {.forwards = false, .minSpeed = 25, .earlyExitRange = 2, .pidSelector = 1});
    chassis.moveToPoint(-19, 0, 900, {.forwards = false, .minSpeed = 45, .earlyExitRange = 2});
    pros::delay(550);
    cascade.stop();
    cascade.lowerToHeight(13); // lower target: holds 16
    // wallReset(); // Distance reset temporarily disabled.
    pros::delay(200);
    claw.open(); // goal 2: score the combo
    pros::delay(150);
    cascade.stop();
    chassis.moveToPoint(-7, -3, 1500, {.minSpeed = 40, .earlyExitRange = 2});
    cascade.returnToBottom(); // was height 3
    chassis.turnToPoint(23.5, 25.5, 1500, {.forwards = false, .minSpeed = 15, .earlyExitRange = 2});
    claw.stop();
    //chassis.moveToPoint(11, 19, 1500, {.forwards = false, .minSpeed = 15, .earlyExitRange = 2});
    chassis.moveToPoint(23.5, 25.5, 1500, {.forwards = false, .minSpeed = 25, .earlyExitRange = 2});
    chassis.waitUntil(28);
    claw.close({.liftAssist = false}); // grab the last pin
    pros::delay(150);
    cascade.stop();
    cascade.moveToHeight(20);
    //chassis.turnToPoint(-20, 21, 1500, {.forwards = false, .minSpeed = 20, .earlyExitRange = 2});
    chassis.moveToPoint(45, 71, 1150, {.forwards = false, .minSpeed = 35, .pidSelector = 1});
    pros::delay(950);
    cascade.stop();
    cascade.lowerToHeight(14); // lower target: holds 18
    pros::delay(200);
    claw.open();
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
    cascade.stop();
    cascade.lowerToHeight(19); // lower target: holds 18
    pros::delay(200);
    claw.open(); // goal 3: score the last pin
    */
  
/*    motiontest::asyncMotions(true); // moves return at once; delays/claw/lift after a move run DURING it
    startPose(5.5, -15, 180);
    distanceOdom.syncToPods();
    auto& claw = superstructure.claw();
    //claw.close({.liftAssist = false}); // intaking from the very first instant: grips the preload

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
    cascade.moveToHeight(13);
    pros::delay(900);
    cascade.stop();
    cascade.lowerToHeight(9.5); // lower target: moveToHeight only raises, so the lift holds 8.5
    pros::delay(250);
    claw.open(); // goal 1: release the preload
    pros::delay(250);
    // move away, drop the lift for the first pin-cone pickup
    chassis.moveToPoint(11, -8, 1500, {.minSpeed = 45, .earlyExitRange = 2});
    cascade.stop();
    pros::delay(100);
    cascade.returnToBottom();
    claw.close({.liftAssist = false}); // jaws pulling in before it reaches the pin
    // backward to the first pin cone combo, swing onto it, grab
    chassis.turnToPoint(14.5, -11.5, 1500, {.forwards = false, .minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(14.5, -11.5, 1400, {.forwards = false, .minSpeed = 35, .earlyExitRange = 2});
    chassis.swingToHeading(0, DriveSide::LEFT, 750, {.minSpeed = 90, .earlyExitRange = 5});
    chassis.waitUntilDone();
    claw.close({.liftAssist = false}); // grab (was manualClaw.close())
    cascade.stop();
    pros::delay(100);
    cascade.moveToHeight(17.5);
    //chassis.turnToPoint(12, -8, 1500, {.minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(10, -5, 1500, {.minSpeed = 55, .earlyExitRange = 4, .pidSelector = 1});
    // backward to the first goal again, score the combo
    chassis.turnToPoint(20, 0, 1500, {.forwards = false, .minSpeed = 30, .earlyExitRange = 3, .pidSelector = 1});
    chassis.moveToPoint(20, 0, 850, {.forwards = false, .minSpeed = 40});
    //chassis.moveToPoint(21, -1, 1500, {.forwards = false, .maxSpeed = 80, .minSpeed = 35, .earlyExitRange = 2, .pidSelector = 1});
    pros::delay(450);
    cascade.stop();
    cascade.lowerToHeight(11); // lower target: holds 12.5
    pros::delay(200);
    claw.open(); // goal 1 again: score the combo
    pros::delay(200);
    cascade.stop();
    // cross to the other side, drop the lift for the second pickup
    //chassis.turnToPoint(-12, -7, 1500, {.minSpeed = 25, .earlyExitRange = 2});
    chassis.moveToPoint(5, -5, 1500, {.minSpeed = 120, .earlyExitRange = 5, .pidSelector = 1});
    chassis.moveToPoint(-12, -9, 1500, {.minSpeed = 40, .earlyExitRange = 4, .pidSelector = 1});
    cascade.returnToBottom(); // was height 2.75
    claw.close({.liftAssist = false});
    // backward to the second pin cone combo, swing onto it, grab
    chassis.turnToPoint(-17.5, -13, 1500, {.forwards = false, .direction = AngularDirection::CW_CLOCKWISE, .minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(-17.5, -13, 1400, {.forwards = false, .minSpeed = 35, .earlyExitRange = 2});
    chassis.swingToHeading(0, DriveSide::RIGHT, 650, {.minSpeed = 75, .earlyExitRange = 5});
    chassis.waitUntilDone();
    //wallReset(); // ~80 ms: back sensor south wall (Y), left sensor west wall (X)
    claw.close({.liftAssist = false}); // grab the combo
    cascade.stop();
    pros::delay(100);
    cascade.moveToHeight(20); // raise for the goal
    chassis.moveToPoint(-8, 0, 1500, {.minSpeed = 45, .earlyExitRange = 3, .pidSelector = 1});
    // backward to the second goal, score the combo
    chassis.turnToPoint(-19, 0, 1500, {.forwards = false, .minSpeed = 25, .earlyExitRange = 2, .pidSelector = 1});
    chassis.moveToPoint(-19, 0, 900, {.forwards = false, .minSpeed = 45, .earlyExitRange = 2});
    pros::delay(550);
    cascade.stop();
    cascade.lowerToHeight(13); // lower target: holds 16
    // wallReset(); // Distance reset temporarily disabled.
    pros::delay(200);
    claw.open(); // goal 2: score the combo
    pros::delay(150);
    cascade.stop();
    chassis.moveToPoint(-7, -3, 1500, {.minSpeed = 40, .earlyExitRange = 2});
    cascade.returnToBottom(); // was height 3
    chassis.turnToPoint(23.5, 25.5, 1500, {.forwards = false, .minSpeed = 15, .earlyExitRange = 2});
    claw.stop();
    //chassis.moveToPoint(11, 19, 1500, {.forwards = false, .minSpeed = 15, .earlyExitRange = 2});
    chassis.moveToPoint(23.5, 25.5, 1500, {.forwards = false, .minSpeed = 25, .earlyExitRange = 2});
    chassis.waitUntil(28);
    claw.close({.liftAssist = false}); // grab the last pin
    pros::delay(150);
    cascade.stop();
    cascade.moveToHeight(20);
    //chassis.turnToPoint(-20, 21, 1500, {.forwards = false, .minSpeed = 20, .earlyExitRange = 2});
    chassis.moveToPoint(45, 71, 1150, {.forwards = false, .minSpeed = 35, .pidSelector = 1});
    pros::delay(950);
    cascade.stop();
    cascade.lowerToHeight(14); // lower target: holds 18
    pros::delay(200);
    claw.open();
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
    cascade.stop();
    cascade.lowerToHeight(19); // lower target: holds 18
    pros::delay(200);
    claw.open(); // goal 3: score the last pin
    */
     // <- closes the block you commented out above ("move away, drop the lift..."). Delete this line and that /* together.
}



// farSideTwoGoal: the live (uncommented) code of Solo AWP as of 2026-12-23; edit freely.
void farSideTwoGoal() {
     auto& cascade = superstructure.cascade();
    motiontest::asyncMotions(true); // moves return at once; delays/claw/lift after a move run DURING it
    startPose(-4.25, -15.5, 180);
    // Y from the front distance sensor (P1) off the south wall, before anything
    // moves. A missing or rejected reading, or one more than 6 in from the
    // seeded Y, leaves the pose alone.
    resetYFromFront();
    distanceOdom.syncToPods();
    auto& claw = superstructure.claw();
    claw.close();
    //claw.close(); // intaking from the very first instant: grips the preload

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
    chassis.moveToPoint(-18.625, -3, 1100, {.forwards = false, .minSpeed = 55, .pidSelector = 1});
    cascade.moveToHeight(13);
    chassis.waitUntil(20);
    cascade.stop();
    cascade.lowerToHeight(8.5); // lower target: moveToHeight only raises, so the lift holds 8.5
    pros::delay(250);
    claw.open(); // goal 1: release the preload
    pros::delay(100);
    // move away, drop the lift for the first pin-cone pickup
    chassis.moveToPoint(-13, -8, 1500, {.minSpeed = 45, .earlyExitRange = 3});
    cascade.stop();
    pros::delay(100);
    cascade.returnToBottom();
    claw.matchload(); // jaws pulling in before it reaches the pin
    // backward to the first pin cone combo, swing onto it, grab
    chassis.turnToPoint(-16.75, -10, 1500, {.forwards = false, .minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(-16.75, -10, 1400, {.forwards = false, .minSpeed = 30, .earlyExitRange = 2});
    chassis.swingToHeading(0, DriveSide::RIGHT, 650, {.minSpeed = 90, .earlyExitRange = 5});
    chassis.waitUntilDone();
    claw.close(); // grip the pin
    cascade.stop();
    pros::delay(100);
    cascade.moveToHeight(17.5);
    //chassis.turnToPoint(12, -8, 1500, {.minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(-12, -10, 1500, {.minSpeed = 35, .earlyExitRange = 4, .pidSelector = 1});
    // backward to the first goal again, score the combo
    chassis.turnToPoint(-21, -3, 1500, {.forwards = false, .minSpeed = 30, .earlyExitRange = 3, .pidSelector = 1});
    chassis.moveToPoint(-21, -3, 900, {.forwards = false, .minSpeed = 40});
    //chassis.moveToPoint(-21, -3.5, 1100, {.forwards = false, .minSpeed = 35, .pidSelector = 1});
    pros::delay(550);
    cascade.stop();
    cascade.returnToBottom4V();
    pros::delay(200);
    claw.matchload(); // goal 1 again: score the combo
    pros::delay(150);
    cascade.stop();
    // cross to the other side, drop the lift for the second pickup
    //chassis.turnToPoint(-12, -7, 1500, {.minSpeed = 25, .earlyExitRange = 2});
    chassis.moveToPoint(-11, -7, 1500, {.minSpeed = 40, .earlyExitRange = 2, .pidSelector = 1});
    chassis.turnToPoint(14.5, -10, 1500, {.forwards = false, .direction = AngularDirection::CW_CLOCKWISE, .minSpeed = 20, .earlyExitRange = 2, .pidSelector = 3});
    cascade.returnToBottom();
    chassis.moveToPoint(14.5, -10, 1500, {.forwards = false, .minSpeed = 20, .earlyExitRange = 1});
    chassis.swingToHeading(0, DriveSide::LEFT, 700, {.minSpeed = 70, .earlyExitRange = 5});
    chassis.waitUntilDone();
    claw.close(); // grip the pin
    cascade.stop();
    wallReset(); // ~80 ms: back sensor south wall (Y), left sensor west wall (X)
    pros::delay(100);
    cascade.moveToHeight(19);
    //chassis.turnToPoint(12, -8, 1500, {.minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(12, -10, 1500, {.minSpeed = 35, .earlyExitRange = 4, .pidSelector = 1});
    // backward to the first goal again, score the combo
    chassis.turnToPoint(21, -3.5, 1500, {.forwards = false, .minSpeed = 30, .earlyExitRange = 3, .pidSelector = 1});
    chassis.moveToPoint(21, -3.5, 900, {.forwards = false, .minSpeed = 40});
    //chassis.moveToPoint(21, -3.5, 1100, {.forwards = false, .minSpeed = 35, .pidSelector = 1});
    pros::delay(550);
    cascade.stop();
    cascade.returnToBottom4V();
    pros::delay(200);
    claw.open(); // goal 1 again: score the combo
    pros::delay(150);
    cascade.stop();
    chassis.moveToPoint(13, -8, 1100, {.minSpeed = 35, .earlyExitRange = 2});
    chassis.turnToPoint(-21, 21, 1500, {.forwards = false, .minSpeed = 15, .earlyExitRange = 2});
    /*chassis.moveToPoint(-2, 24, 1100, {.forwards = false, .minSpeed = 15, .pidSelector = 1});
    cascade.returnToBottom();
    chassis.waitUntil(32);
    claw.close({.liftAssist = false}); // jaws pulling in before it reaches the pin
    chassis.moveToPoint(-1, 43, 1200, {.forwards = false, .maxSpeed = 80, .minSpeed = 30, .pidSelector = 1});
    cascade.moveToHeight(23);
    chassis.waitUntil(18);
    cascade.returnToBottom4V();
    pros::delay(200);
    claw.open();
    pros::delay(100);
    chassis.moveToPoint(-1, 24, 1200, {.minSpeed = 40, .earlyExitRange = 3});*/
    chassis.moveToPoint(-21, 21, 1800, {.forwards = false, .minSpeed = 30, .earlyExitRange = 1, .pidSelector = 1});
    cascade.returnToBottom();
    chassis.waitUntil(40);
    claw.close({.liftAssist = false}); // jaws pulling in before it reaches the pin
    chassis.moveToPoint(-48, 69, 1200, {.forwards = false, .minSpeed = 20, .pidSelector = 1});
    cascade.moveToHeight(19);
    chassis.waitUntil(52);
    cascade.returnToBottom4V();
    pros::delay(200);
    claw.open();

    //chassis.moveToPoint(-42, 58, 1200, {.minSpeed = 60, .earlyExitRange = 3, .pidSelector = 1});
    //chassis.moveToPoint(-68, 58, 1200, {.minSpeed = 60, .pidSelector = 1});
}

// farSideCap: starts as an exact copy of farSideTwoGoal (copied 2026-12-23); edit freely.
void farSideCap() {
    auto& cascade = superstructure.cascade();
    motiontest::asyncMotions(true); // moves return at once; delays/claw/lift after a move run DURING it
    startPose(-4.25, -15.5, 180);
    // Y from the front distance sensor (P1) off the south wall, before anything
    // moves. A missing or rejected reading, or one more than 6 in from the
    // seeded Y, leaves the pose alone.
    resetYFromFront();
    distanceOdom.syncToPods();
    auto& claw = superstructure.claw();
    claw.close();
    //claw.close(); // intaking from the very first instant: grips the preload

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
    chassis.moveToPoint(-18.625, -3, 1100, {.forwards = false, .minSpeed = 55, .pidSelector = 1});
    cascade.moveToHeight(13);
    chassis.waitUntil(20);
    cascade.stop();
    cascade.lowerToHeight(8.5); // lower target: moveToHeight only raises, so the lift holds 8.5
    pros::delay(250);
    claw.open(); // goal 1: release the preload
    pros::delay(100);
    // move away, drop the lift for the first pin-cone pickup
    chassis.moveToPoint(-13, -8, 1500, {.minSpeed = 45, .earlyExitRange = 3});
    cascade.stop();
    pros::delay(100);
    cascade.returnToBottom();
    claw.matchload(); // jaws pulling in before it reaches the pin
    // backward to the first pin cone combo, swing onto it, grab
    chassis.turnToPoint(-16.75, -10, 1500, {.forwards = false, .minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(-16.75, -10, 1400, {.forwards = false, .minSpeed = 30, .earlyExitRange = 2});
    chassis.swingToHeading(0, DriveSide::RIGHT, 650, {.minSpeed = 90, .earlyExitRange = 5});
    chassis.waitUntilDone();
    claw.close(); // grip the pin
    cascade.stop();
    pros::delay(100);
    cascade.moveToHeight(17.5);
    //chassis.turnToPoint(12, -8, 1500, {.minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(-12, -10, 1500, {.minSpeed = 35, .earlyExitRange = 4, .pidSelector = 1});
    // backward to the first goal again, score the combo
    chassis.turnToPoint(-21, -3, 1500, {.forwards = false, .minSpeed = 30, .earlyExitRange = 3, .pidSelector = 1});
    chassis.moveToPoint(-21, -3, 900, {.forwards = false, .minSpeed = 40});
    //chassis.moveToPoint(-21, -3.5, 1100, {.forwards = false, .minSpeed = 35, .pidSelector = 1});
    pros::delay(550);
    cascade.stop();
    cascade.returnToBottom4V();
    pros::delay(500);
    claw.open(); // goal 1 again: score the combo
    pros::delay(150);
    cascade.stop();
    claw.matchload(); // prepare for the next pickup
    // cross to the other side, drop the lift for the second pickup
    //chassis.turnToPoint(-12, -7, 1500, {.minSpeed = 25, .earlyExitRange = 2});
    chassis.moveToPoint(-11, -7, 1500, {.minSpeed = 40, .earlyExitRange = 2, .pidSelector = 1});
    chassis.turnToPoint(15.5, -11.5, 1500, {.forwards = false, .direction = AngularDirection::CW_CLOCKWISE, .minSpeed = 20, .earlyExitRange = 2, .pidSelector = 3});
    cascade.returnToBottom();
    chassis.moveToPoint(15.5, -11.5, 1500, {.forwards = false, .minSpeed = 20, .earlyExitRange = 1});
    chassis.swingToHeading(0, DriveSide::LEFT, 700, {.minSpeed = 70, .earlyExitRange = 5});
    chassis.waitUntilDone();
    claw.close(); // grip the pin
    cascade.stop();
    wallReset(); // ~80 ms: back sensor south wall (Y), left sensor west wall (X)
    pros::delay(100);
    cascade.moveToHeight(19);
    //chassis.turnToPoint(12, -8, 1500, {.minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(12, -10, 1500, {.minSpeed = 35, .earlyExitRange = 4, .pidSelector = 1});
    // backward to the first goal again, score the combo
    chassis.turnToPoint(21, -3.5, 1500, {.forwards = false, .minSpeed = 30, .earlyExitRange = 3, .pidSelector = 1});
    chassis.moveToPoint(21, -3.5, 900, {.forwards = false, .minSpeed = 40});
    //chassis.moveToPoint(21, -3.5, 1100, {.forwards = false, .minSpeed = 35, .pidSelector = 1});
    pros::delay(550);
    cascade.stop();
    cascade.returnToBottom4V();
    pros::delay(200);
    claw.open(); // goal 1 again: score the combo
    pros::delay(150);
    cascade.stop();
    chassis.moveToPoint(13, -8, 1100, {.minSpeed = 35, .earlyExitRange = 2});
    chassis.turnToPoint(-21, 21, 1500, {.forwards = false, .minSpeed = 15, .earlyExitRange = 2});
    /*chassis.moveToPoint(-2, 24, 1100, {.forwards = false, .minSpeed = 15, .pidSelector = 1});
    cascade.returnToBottom();
    chassis.waitUntil(32);
    claw.close({.liftAssist = false}); // jaws pulling in before it reaches the pin
    chassis.moveToPoint(-1, 43, 1200, {.forwards = false, .maxSpeed = 80, .minSpeed = 30, .pidSelector = 1});
    cascade.moveToHeight(23);
    chassis.waitUntil(18);
    cascade.returnToBottom4V();
    pros::delay(200);
    claw.open();
    pros::delay(100);
    chassis.moveToPoint(-1, 24, 1200, {.minSpeed = 40, .earlyExitRange = 3});*/
    chassis.moveToPoint(-21, 21, 1800, {.forwards = false, .minSpeed = 30, .earlyExitRange = 1, .pidSelector = 1});
    cascade.returnToBottom();
    chassis.waitUntil(40);
    claw.close({.liftAssist = false}); // jaws pulling in before it reaches the pin
    chassis.moveToPoint(-48, 69, 1200, {.forwards = false, .minSpeed = 20, .pidSelector = 1});
    cascade.moveToHeight(19);
    chassis.waitUntil(52);
    cascade.returnToBottom4V();
    pros::delay(200);
    claw.open();

    //chassis.moveToPoint(-42, 58, 1200, {.minSpeed = 60, .earlyExitRange = 3, .pidSelector = 1});
    //chassis.moveToPoint(-68, 58, 1200, {.minSpeed = 60, .pidSelector = 1});
}

// farSideTwoPinCap: starts as an exact copy of farSideCap (copied 2026-12-24); edit freely.
void farSideTwoPinCap() {
    auto& cascade = superstructure.cascade();
    motiontest::asyncMotions(true); // moves return at once; delays/claw/lift after a move run DURING it
    startPose(-4.25, -15.5, 180);
    // Y from the front distance sensor (P1) off the south wall, before anything
    // moves. A missing or rejected reading, or one more than 6 in from the
    // seeded Y, leaves the pose alone.
    resetYFromFront();
    distanceOdom.syncToPods();
    auto& claw = superstructure.claw();
    claw.close();
    //claw.close(); // intaking from the very first instant: grips the preload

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
    chassis.moveToPoint(-18.625, -3, 1100, {.forwards = false, .minSpeed = 55, .pidSelector = 1});
    cascade.moveToHeight(13);
    chassis.waitUntil(20);
    cascade.stop();
    cascade.lowerToHeight(8.5); // lower target: moveToHeight only raises, so the lift holds 8.5
    pros::delay(250);
    claw.open(); // goal 1: release the preload
    pros::delay(100);
    // move away, drop the lift for the first pin-cone pickup
    chassis.moveToPoint(-13, -8, 1500, {.minSpeed = 45, .earlyExitRange = 3});
    cascade.stop();
    pros::delay(100);
    cascade.returnToBottom();
    claw.matchload(); // jaws pulling in before it reaches the pin
    // backward to the first pin cone combo, swing onto it, grab
    chassis.turnToPoint(-16.75, -10, 1500, {.forwards = false, .minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(-16.75, -10, 1400, {.forwards = false, .minSpeed = 30, .earlyExitRange = 2});
    chassis.swingToHeading(0, DriveSide::RIGHT, 650, {.minSpeed = 90, .earlyExitRange = 5});
    chassis.waitUntilDone();
    claw.close(); // grip the pin
    cascade.stop();
    pros::delay(100);
    cascade.moveToHeight(15.5);
    //chassis.turnToPoint(12, -8, 1500, {.minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(-12, -10, 1500, {.minSpeed = 35, .earlyExitRange = 4, .pidSelector = 1});
    // backward to the first goal again, score the combo
    chassis.turnToPoint(-21, -3, 1500, {.forwards = false, .minSpeed = 30, .earlyExitRange = 3, .pidSelector = 1});
    chassis.moveToPoint(-21, -3, 900, {.forwards = false, .minSpeed = 40});
    //chassis.moveToPoint(-21, -3.5, 1100, {.forwards = false, .minSpeed = 35, .pidSelector = 1});
    pros::delay(550);
    cascade.stop();
    cascade.returnToBottom4V();
    pros::delay(200);
    claw.open(); // goal 1 again: score the combo
    pros::delay(150);
    cascade.stop();
    // cross to the other side, drop the lift for the second pickup
    //chassis.turnToPoint(-12, -7, 1500, {.minSpeed = 25, .earlyExitRange = 2});
    chassis.moveToPoint(-11, -7, 1500, {.minSpeed = 40, .earlyExitRange = 2, .pidSelector = 1});
    claw.matchload();
    chassis.turnToPoint(14.5, -10, 1500, {.forwards = false, .direction = AngularDirection::CW_CLOCKWISE, .minSpeed = 20, .earlyExitRange = 2, .pidSelector = 3});
    cascade.returnToBottom();
    chassis.moveToPoint(14.5, -10, 1500, {.forwards = false, .minSpeed = 20, .earlyExitRange = 1});
    chassis.swingToHeading(0, DriveSide::LEFT, 700, {.minSpeed = 70, .earlyExitRange = 5});
    chassis.waitUntilDone();
    claw.close(); // grip the pin
    cascade.stop();
    wallReset(); // ~80 ms: back sensor south wall (Y), left sensor west wall (X)
    pros::delay(100);

    //chassis.turnToPoint(12, -8, 1500, {.minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(12, -10, 1600, {.minSpeed = 35, .earlyExitRange = 4, .pidSelector = 1});
    chassis.moveToPoint(8, -2.5, 1600, {.minSpeed = 35, .earlyExitRange = 4, .pidSelector = 1});
    // backward to the first goal again, score the combo
    //chassis.moveToPoint(10, 4, 1600, {.minSpeed = 35, .earlyExitRange = 4, .pidSelector = 1});
    chassis.turnToPoint(-25, -2.5, 1600, {.forwards = false, .minSpeed = 30, .earlyExitRange = 3, .pidSelector = 1});

    chassis.moveToPoint(-25, -2.5, 1600, {.forwards = false,.maxSpeed = 60, .minSpeed = 0});
    cascade.moveToHeight(24);
    //chassis.moveToPoint(21, -3.5, 1100, {.forwards = false, .minSpeed = 35, .pidSelector = 1});
    pros::delay(1400);
    cascade.stop();
    cascade.lowerToHeight(15);
    pros::delay(200);
    claw.open(); // goal 1 again: score the combo
    pros::delay(150);
    cascade.stop();

    chassis.moveToPoint(-12, -2.5, 1500, { .minSpeed = 40});
    cascade.returnToBottom4V();
    chassis.turnToPoint(-24, -12, 1500, {.forwards = false, .minSpeed = 30, .earlyExitRange = 3, .pidSelector = 1});
    chassis.moveToPoint(-24, -12, 1500, {.forwards = false, .minSpeed = 30, .earlyExitRange = 3, .pidSelector = 1});
    chassis.turnToPoint(-69, -12, 1500, {.forwards = false, .minSpeed = 30, .earlyExitRange = 3, .pidSelector = 1});

   /* chassis.turnToPoint(0, 20, 1200,{.forwards = false});
    chassis.moveToPoint(0, 18, 1200, {.forwards = false, .minSpeed = 10});
    chassis.waitUntil(18);
    claw.close(); // grip the pin
    pros::delay(100);
    cascade.moveToHeight(18);
    chassis.moveToPoint(0, 46, 1300, {.forwards = false, .minSpeed = 10});*/



    //chassis.moveToPoint(-42, 58, 1200, {.minSpeed = 60, .earlyExitRange = 3, .pidSelector = 1});
    //chassis.moveToPoint(-68, 58, 1200, {.minSpeed = 60, .pidSelector = 1});
}

// Two-wall-pin Solo AWP from f3c4ef7 (December 18, 2026).
void soloAWP2() {
    auto& cascade = superstructure.cascade();
    motiontest::asyncMotions(true); // moves return at once; delays/claw/lift after a move run DURING it
    startPose(5.625, -15.5, 180);
    distanceOdom.syncToPods();
    auto& claw = superstructure.claw();
    claw.close();
    //claw.close(); // intaking from the very first instant: grips the preload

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
    chassis.moveToPoint(16.625, -3.5, 1200, {.forwards = false, .minSpeed = 45, .pidSelector = 1});
    cascade.moveToHeight(13);
    pros::delay(900);
    cascade.stop();
    cascade.lowerToHeight(8.5); // lower target: moveToHeight only raises, so the lift holds 8.5
    pros::delay(250);
    claw.open(); // goal 1: release the preload
    pros::delay(250);
    // move away, drop the lift for the first pin-cone pickup
    chassis.moveToPoint(11, -8, 1500, {.minSpeed = 45, .earlyExitRange = 1});
    cascade.stop();
    pros::delay(100);
    cascade.returnToBottom();
    claw.matchload(); // jaws pulling in before it reaches the pin
    // backward to the first pin cone combo, swing onto it, grab
    chassis.turnToPoint(16.5, -11.5, 1500, {.forwards = false, .minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(16.5, -11.5, 1400, {.forwards = false, .minSpeed = 35, .earlyExitRange = 2});
    chassis.swingToHeading(0, DriveSide::LEFT, 750, {.minSpeed = 90, .earlyExitRange = 5});
    chassis.waitUntilDone();
    claw.close(); // grab
    cascade.stop();
    pros::delay(100);
    cascade.moveToHeight(17.5);
    //chassis.turnToPoint(12, -8, 1500, {.minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(10, -5, 1500, {.minSpeed = 55, .earlyExitRange = 4, .pidSelector = 1});
    // backward to the first goal again, score the combo
    chassis.turnToPoint(20, 0, 1500, {.forwards = false, .minSpeed = 30, .earlyExitRange = 3, .pidSelector = 1});
    chassis.moveToPoint(20, 0, 850, {.forwards = false, .minSpeed = 40});
    //chassis.moveToPoint(21, -1, 1500, {.forwards = false, .maxSpeed = 80, .minSpeed = 35, .earlyExitRange = 2, .pidSelector = 1});
    pros::delay(450);
    cascade.stop();
    cascade.lowerToHeight(11); // lower target: holds 12.5
    pros::delay(200);
    claw.open(); // goal 1 again: score the combo
    pros::delay(200);
    cascade.stop();
    // cross to the other side, drop the lift for the second pickup
    //chassis.turnToPoint(-12, -7, 1500, {.minSpeed = 25, .earlyExitRange = 2});
    chassis.moveToPoint(5, -5, 1500, {.minSpeed = 120, .earlyExitRange = 5, .pidSelector = 1});
    chassis.moveToPoint(-12, -9, 1500, {.minSpeed = 40, .earlyExitRange = 4, .pidSelector = 1});
    cascade.returnToBottom(); // was height 2.75
    claw.matchload();
    // backward to the second pin cone combo, swing onto it, grab
    chassis.turnToPoint(-17.5, -13, 1500, {.forwards = false, .direction = AngularDirection::CW_CLOCKWISE, .minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(-17.5, -13, 1400, {.forwards = false, .minSpeed = 15, .earlyExitRange = 2});
    chassis.swingToHeading(0, DriveSide::RIGHT, 650, {.minSpeed = 75, .earlyExitRange = 5});
    chassis.waitUntilDone();
    //wallReset(); // ~80 ms: back sensor south wall (Y), left sensor west wall (X)
    claw.close(); // grab the combo
    cascade.stop();
    pros::delay(100);
    cascade.moveToHeight(20); // raise for the goal
    chassis.moveToPoint(-8, 0, 1500, {.minSpeed = 45, .earlyExitRange = 3, .pidSelector = 1});
    // backward to the second goal, score the combo
    chassis.turnToPoint(-19, 0, 1500, {.forwards = false, .minSpeed = 15, .earlyExitRange = 1, .pidSelector = 1});
    chassis.moveToPoint(-19, 0, 900, {.forwards = false, .minSpeed = 45, .earlyExitRange = 2});
    pros::delay(550);
    cascade.stop();
    cascade.lowerToHeight(13); // lower target: holds 16
    // wallReset(); // Distance reset temporarily disabled.
    pros::delay(200);
    claw.open(); // goal 2: score the combo
    pros::delay(150);
    cascade.stop();
    chassis.moveToPoint(-7, -3, 1500, {.minSpeed = 40, .earlyExitRange = 2});
    cascade.returnToBottom(); // was height 3
    chassis.turnToPoint(23.5, 25.5, 1500, {.forwards = false, .minSpeed = 15, .earlyExitRange = 1});
    claw.stop();
    //chassis.moveToPoint(11, 19, 1500, {.forwards = false, .minSpeed = 15, .earlyExitRange = 2});
    chassis.moveToPoint(23.5, 25.5, 1500, {.forwards = false, .minSpeed = 25, .earlyExitRange = 2});
    chassis.waitUntil(28);
    claw.close(); // grab the last pin
    pros::delay(150);
    cascade.stop();
    cascade.moveToHeight(25.5);
    chassis.turnToPoint(22.5, 0, 750, {.forwards = false, .pidSelector = 2});
    chassis.moveToPoint(22.5, 5, 1850, {.forwards = false, .minSpeed = 40});
    pros::delay(1250);
    cascade.returnToBottom6V();
    claw.open(); // goal 3: score the last pin
    pros::delay(150);
     // goal 3: score the last pin
    /*chassis.moveToPoint(24, 3, 1100, {.forwards = false, .minSpeed = 45, .pidSelector = 1});
    pros::delay(900);
    cascade.stop();
    cascade.lowerToHeight(19); // lower target: holds 18
    pros::delay(200);
    claw.open(); // goal 3: score the last pin
    */
     // <- closes the block you commented out above ("move away, drop the lift..."). Delete this line and that /* together.
}

void twoPinStack() {
    auto& cascade = superstructure.cascade();
    motiontest::asyncMotions(true); // Queue drive moves so route delays and lift requests can overlap them.
    startPose(7.8, -14.5, 215);
    distanceOdom.syncToPods();
    cascade.moveToHeight(8.5);
    pros::delay(300);
    chassis.moveToPoint(22, -1, 850, {.forwards = false, .minSpeed = 15});
    pros::delay(500);
    cascade.stop();
    cascade.moveToHeight(5.5);
    pros::delay(200);
    pros::delay(200);
    // score preload
    // move away, lower for the first pin-cone pickup
    chassis.moveToPoint(11, -8, 1500, {.minSpeed = 45, .earlyExitRange = 2});
    cascade.stop();
    pros::delay(100);
    cascade.moveToHeight(2.75);
    // backward to the first pin cone combo, swing onto it, grab
    chassis.turnToPoint(14.5, -11.5, 1500, {.forwards = false, .minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(14.5, -11.5, 1400, {.forwards = false, .minSpeed = 35, .earlyExitRange = 2});
    chassis.swingToHeading(0, DriveSide::LEFT, 750, {.minSpeed = 70, .earlyExitRange = 5});
    chassis.waitUntilDone();
    cascade.stop();
    pros::delay(100);
    cascade.moveToHeight(12.5);
    //chassis.moveToPoint(17, -8, 1500, {.maxSpeed = 60, .minSpeed = 5, .earlyExitRange = 1, .pidSelector = 1});
    chassis.moveToPoint(10, -2, 1500, {.minSpeed = 45, .earlyExitRange = 3, .pidSelector = 1});
    // backward to the first goal again, score the combo
    chassis.turnToPoint(20, 0, 1500, {.forwards = false, .minSpeed = 25, .earlyExitRange = 3, .pidSelector = 1});
    chassis.moveToPoint(20, 0, 600, {.forwards = false, .minSpeed = 30});
    cascade.stop();
    pros::delay(300);
    cascade.moveToHeight(7);
    pros::delay(300);
    pros::delay(200);
    cascade.stop();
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
    auto& cascade = superstructure.cascade();
    motiontest::asyncMotions(true); // moves return at once; delays/claw/lift after a move run DURING it
    startPose(5.625, -15.5, 180);
    //startPose(41.25, 0, 90);
    // Y from the front distance sensor (P1) off the south wall, before anything
    // moves. A missing or rejected reading, or one more than 6 in from the
    // seeded Y, leaves the pose alone.
    distanceOdom.syncToPods();
    auto& claw = superstructure.claw();
    constexpr robot::subsystems::ClawCloseOptions skillsGrip{.fullVoltage = true};
    claw.close(skillsGrip);
    //claw.close(); // intaking from the very first instant: grips the preload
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
    chassis.moveToPoint(16.625, -3.5, 1200, {.forwards = false, .minSpeed = 45, .pidSelector = 1});
    cascade.moveToHeight(13);
    chassis.waitUntil(19);
    cascade.stop();
    cascade.lowerToHeight(8.5); // lower target: moveToHeight only raises, so the lift holds 8.5
    pros::delay(250);
    claw.open(); // goal 1: release the preload
    pros::delay(200);
    // move away, drop the lift for the first pin-cone pickup
    chassis.moveToPoint(12, -7, 1500, {.minSpeed = 45, .earlyExitRange = 1});
    cascade.stop();
    pros::delay(100);
    cascade.returnToBottom();
    claw.matchload(); // jaws pulling in before it reaches the pin
    // backward to the first pin cone combo, swing onto it, grab
    chassis.turnToPoint(15.5, -11.5, 1500, {.forwards = false, .minSpeed = 30, .earlyExitRange = 3});
    chassis.moveToPoint(15.5, -11.5, 1400, {.forwards = false, .minSpeed = 35, .earlyExitRange = 2});
    chassis.swingToHeading(0, DriveSide::LEFT, 700, {.minSpeed = 90, .earlyExitRange = 5});
    chassis.waitUntilDone();
    wallReset();
    claw.close(skillsGrip); // grip the pin
    cascade.stop();
    pros::delay(100);
    cascade.moveToHeight(17.5);
    //chassis.turnToPoint(12, -8, 1500, {.minSpeed = 20, .earlyExitRange = 3});
    chassis.moveToPoint(35, -10, 1500, {.minSpeed = 25, .earlyExitRange = 4, .pidSelector = 1});
    // backward to the first goal again, score the combo
    chassis.turnToPoint(26, -2, 1500, {.forwards = false, .minSpeed = 30, .earlyExitRange = 3, .pidSelector = 1});
    chassis.moveToPoint(26, -2, 900, {.forwards = false, .minSpeed = 40});
    //chassis.moveToPoint(21, -1, 1500, {.forwards = false, .maxSpeed = 80, .minSpeed = 35, .earlyExitRange = 2, .pidSelector = 1});
    pros::delay(500);
    cascade.stop();
    cascade.lowerToHeight(11); // lower target: holds 12.5
    pros::delay(200);
    claw.open(); // goal 1 again: score the combo
    pros::delay(200);
    cascade.stop();
    // cross to the other side, drop the lift for the second pickup
    //chassis.turnToPoint(-12, -7, 1500, {.minSpeed = 25, .earlyExitRange = 2});
    chassis.moveToPoint(39, -9, 1500, {.minSpeed = 40, .earlyExitRange = 2, .pidSelector = 1});
    //chassis.moveToPoint(-12, -9, 1500, {.minSpeed = 40, .earlyExitRange = 4, .pidSelector = 1});
    cascade.returnToBottom4V();
    claw.open();
    // backward to the second pin cone combo, swing onto it, grab
    chassis.turnToPoint(48, 0, 1500, {.forwards = false, .direction = AngularDirection::CW_CLOCKWISE, .minSpeed = 20, .earlyExitRange = 1});
    chassis.moveToPoint(48, 0, 1400, {.forwards = false, .minSpeed = 20, .earlyExitRange = 1});
    pros::delay(250);
    claw.close(skillsGrip); // grip the combo
    chassis.moveToPoint(26, 1, 1650, {.forwards = false, .minSpeed = 25, .pidSelector = 1});
    cascade.stop();
    cascade.moveToHeight(24); // raise for the goal
    pros::delay(1300);
    cascade.stop();
    cascade.returnToBottom4V();
    pros::delay(200);
    claw.open(); // goal 2: score the combo
    resetYFromRight();
     pros::delay(150);
    chassis.moveToPoint(36, 0, 1500, {.minSpeed = 25, .earlyExitRange = 2});
    pros::delay(50);
    claw.stop();
    chassis.turnToPoint(22.5, 24, 1500, {.forwards = false, .minSpeed = 15, .earlyExitRange = 1, .pidSelector = 1});
    //chassis.moveToPoint(18.5, 19.25, 2000, {.forwards = false, .maxSpeed = 45, .minSpeed = 10, .earlyExitRange = 1});
    chassis.moveToPoint(22.5, 24, 2000, {.forwards = false, .maxSpeed = 60, .minSpeed = 15, .earlyExitRange = 1});
    chassis.waitUntil(18);
    claw.close(skillsGrip); // jaws pulling in before it reaches the pin
    pros::delay(500);
    chassis.moveToPoint(24, 2, 1500, {.forwards = false, .maxSpeed = 60, .minSpeed = 25, .earlyExitRange = 1, .pidSelector = 1});
    cascade.moveToHeight(32.5);
    chassis.waitUntilDone();
    cascade.moveToHeight(26);
    pros::delay(500);
    claw.open();
    cascade.returnToBottom6V();
    pros::delay(500);
    chassis.moveToPoint(22.5, 24, 1300, {.forwards = true, .minSpeed = 35, .earlyExitRange = 2});
    chassis.turnToPoint(57.5, 0, 1500, {.forwards = false, .minSpeed = 35, .earlyExitRange = 1});
    // ----------------------------------
    // FIRST GOAL CYCLE 5:
    // ----------------------------------
    // move to docking point
    chassis.moveToPoint(58.5, 0, 1500, {.forwards = false, .minSpeed = 25});
    claw.matchload();
    //move into matchloader
    chassis.turnToPoint(58.5, -20, 1000, {.forwards = false, .minSpeed = 35, .earlyExitRange = 1, .pidSelector = 1});
    chassis.moveToPoint(58.5, -13, 1400, {.forwards = false, .minSpeed = 50, .earlyExitRange = 1});
    chassis.waitUntilDone();
    claw.close(skillsGrip);
    resetXFromRight();
    resetYFromBack();
    pros::delay(250);
    cascade.moveToHeight(8);
    // move backwards to docking position
    chassis.moveToPoint(58.5, 0, 1500, {.forwards = true, .minSpeed = 35, .earlyExitRange = 0.75});
    // move to other alliance goal
    chassis.turnToPoint(28, 0, 1000, {.forwards = false, .minSpeed = 35, .earlyExitRange = 1});
    chassis.moveToPoint(28, 0, 1300, {.forwards = false, .maxSpeed = 50, .earlyExitRange = 1.5});
    cascade.moveToHeight(36.5); // raise to score
    chassis.waitUntilDone();
    cascade.stop();
    cascade.lowerToHeight(30.5);
    pros::delay(500);
    claw.open();
    pros::delay(250);
    cascade.returnToBottom6V();
    // --------------------------------------------
    // CYCLE 1
     // --------------------------------------------
    // move to docking point
    chassis.moveToPoint(58.5, 0, 1300, {.forwards = true});
    claw.matchload();
    //move into matchloader
    chassis.turnToPoint(58.5, -13, 1000, {.forwards = false, .minSpeed = 35, .earlyExitRange = 1});
    chassis.moveToPoint(58.5, -13, 1400, {.forwards = false, .minSpeed = 50, .earlyExitRange = 1});
    chassis.waitUntilDone();
    claw.close(skillsGrip);
    resetXFromRight();
    resetYFromBack();
    pros::delay(250);
    cascade.moveToHeight(8);
    // move backwards to docking position
    chassis.moveToPoint(59, 0, 1300, {.forwards = true, .minSpeed = 45, .earlyExitRange = 0.75});
    // move to other alliance goal
    chassis.turnToPoint(50, 20, 1000, {.forwards = false, .maxSpeed = 70, .minSpeed = 35, .pidSelector = 2});
    cascade.moveToHeight(13.5);
    chassis.moveToPoint(50, 20, 1300, {.forwards = false, .maxSpeed = 70, .minSpeed = 25, .earlyExitRange = 1.5});
    chassis.waitUntilDone();
    cascade.stop();
    cascade.returnToBottom6V();
    pros::delay(250);
    claw.open();
    pros::delay(300);
    // --------------------------------------------
    // CYCLE 2
    // --------------------------------------------
    // move to docking point
    chassis.moveToPoint(58.5, 0, 1300, {.forwards = true, .minSpeed = 35});
    claw.matchload();
    //move into matchloader
    chassis.turnToPoint(58.5, -13, 1000, {.forwards = false, .minSpeed = 35, .earlyExitRange = 1});
    chassis.moveToPoint(58.5, -13, 1400, {.forwards = false, .minSpeed = 50, .earlyExitRange = 1});
    chassis.waitUntilDone();
    claw.close(skillsGrip);
    resetXFromRight();
    resetYFromBack();
    pros::delay(250);
    cascade.moveToHeight(8);
    // move backwards to docking position
    chassis.moveToPoint(59, 0, 1300, {.forwards = true, .minSpeed = 45, .earlyExitRange = 0.75});
    // move to other alliance goal
    chassis.turnToPoint(50, 20, 1000, {.forwards = false, .maxSpeed = 70, .minSpeed = 35, .pidSelector = 2});
    cascade.moveToHeight(16);
    chassis.moveToPoint(50, 20, 1300, {.forwards = false, .maxSpeed = 70, .minSpeed = 25, .earlyExitRange = 1.5});
    chassis.waitUntilDone();
    cascade.stop();
    cascade.lowerToHeight(10.5);
    pros::delay(300);
    claw.open();
    pros::delay(100);
    cascade.returnToBottom6V();
    // --------------------------------------------
    // CYCLE 3
    // --------------------------------------------
    // move to docking point
    chassis.moveToPoint(58.5, 0, 1300, {.forwards = true, .minSpeed = 35});
    claw.matchload();
    //move into matchloader
    chassis.turnToPoint(58.5, -13, 1000, {.forwards = false, .minSpeed = 35, .earlyExitRange = 1});
    chassis.moveToPoint(58.5, -13, 1400, {.forwards = false, .minSpeed = 50, .earlyExitRange = 1});
    chassis.waitUntilDone();
    claw.close(skillsGrip);
    resetXFromRight();
    resetYFromBack();
    pros::delay(250);
    cascade.moveToHeight(8);
    // move backwards to docking position
    chassis.moveToPoint(59, 0, 1300, {.forwards = true, .minSpeed = 45, .earlyExitRange = 0.75});
    // move to other alliance goal
    chassis.turnToPoint(50, 20, 1000, {.forwards = false, .maxSpeed = 70, .minSpeed = 35, .pidSelector = 2});
    cascade.moveToHeight(23.5);
    chassis.moveToPoint(50, 20, 1300, {.forwards = false, .maxSpeed = 70, .minSpeed = 25, .earlyExitRange = 1.5});
    chassis.waitUntilDone();
    cascade.stop();
    cascade.lowerToHeight(17.5);
    pros::delay(300);
    claw.open();
    pros::delay(100);
    cascade.returnToBottom6V();
    // --------------------------------------------
    // CYCLE 4
    // --------------------------------------------
    chassis.moveToPoint(58.5, 0, 1300, {.forwards = true, .minSpeed = 35});
    claw.matchload();
    //move into matchloader
    chassis.turnToPoint(58.5, -13, 1000, {.forwards = false, .minSpeed = 35, .earlyExitRange = 1});
    chassis.moveToPoint(58.5, -13, 1400, {.forwards = false, .minSpeed = 50, .earlyExitRange = 1});
    chassis.waitUntilDone();
    claw.close(skillsGrip);
    resetXFromRight();
    resetYFromBack();
    pros::delay(250);
    cascade.moveToHeight(8);
    // move backwards to docking position
    chassis.moveToPoint(59, 0, 1300, {.forwards = true, .minSpeed = 45, .earlyExitRange = 0.75});
    // move to other alliance goal
    chassis.turnToPoint(50, 20, 1000, {.forwards = false, .maxSpeed = 70, .minSpeed = 35, .pidSelector = 2});
    cascade.moveToHeight(30);
    chassis.moveToPoint(50, 20, 1300, {.forwards = false, .maxSpeed = 70, .minSpeed = 25, .earlyExitRange = 1.5});
    chassis.waitUntilDone();
    cascade.stop();
    cascade.lowerToHeight(24);
    pros::delay(300);
    claw.open();
    pros::delay(100);
    cascade.returnToBottom6V();
    // --------------------------------------------
    // CYCLE 5
    // --------------------------------------------
    // move to docking point
    chassis.moveToPoint(58.5, 0, 1300, {.forwards = true, .minSpeed = 35});
    claw.matchload();
    //move into matchloader
    chassis.turnToPoint(58.5, -13, 1000, {.forwards = false, .minSpeed = 35, .earlyExitRange = 1});
    chassis.moveToPoint(58.5, -13, 1400, {.forwards = false, .minSpeed = 50, .earlyExitRange = 1});
    chassis.waitUntilDone();
    claw.close(skillsGrip);
    resetXFromRight();
    resetYFromBack();
    pros::delay(250);
    cascade.moveToHeight(8);
    // move backwards to docking position
    chassis.moveToPoint(59, 0, 1300, {.forwards = true, .minSpeed = 45, .earlyExitRange = 0.75});
    // move to other alliance goal
    chassis.turnToPoint(50, 20, 1000, {.forwards = false, .maxSpeed = 70, .minSpeed = 35, .pidSelector = 2});
    cascade.moveToHeight(38);
    chassis.moveToPoint(50, 20, 1300, {.forwards = false, .maxSpeed = 60, .minSpeed = 25, .earlyExitRange = 1.5});
    chassis.waitUntilDone();
    cascade.stop();
    cascade.lowerToHeight(34);
    pros::delay(700);
    claw.open();
    cascade.returnToBottom6V();
    // sixth pin
    chassis.moveToPoint(58.5, 0, 1300, {.forwards = true, .minSpeed = 30});
    claw.matchload();
    //move into matchloader
    chassis.turnToPoint(58.5, -13, 1500, {.forwards = false, .minSpeed = 35, .earlyExitRange = 1, .pidSelector = 2});
    chassis.moveToPoint(58.5, -13, 1400, {.forwards = false, .minSpeed = 50, .earlyExitRange = 1});
    chassis.waitUntilDone();
    claw.close(skillsGrip);
    resetXFromRight();
    resetYFromBack();
    pros::delay(250);
    cascade.moveToHeight(8);
    // move backwards to docking position
    chassis.moveToPoint(58.5, 45, 2000, {.forwards = true, .minSpeed = 25});
    cascade.moveToHeight(8);
    cascade.stop();
    chassis.turnToHeading(90, 1500, {.minSpeed = 45, .earlyExitRange = 1});
    chassis.moveToPoint(71, 48, 1000, {.forwards = true, .minSpeed = 35, .earlyExitRange = 1});
    superstructure.activeToggle().alignToAlliance(2000);
    cascade.moveToHeight(20);
    motiontest::chainNextMotion(); // Goes before the first move, not between them.
    chassis.moveToPoint(30, 54, 1300, {.forwards = false, .minSpeed = 65, .earlyExitRange = 4});
    chassis.moveToPoint(6, 48, 1500, {.forwards = false, .minSpeed = 35, .earlyExitRange = 1.5, .pidSelector = 1});
    chassis.waitUntilDone();
    cascade.lowerToHeight(12);
    pros::delay(250);
    claw.open();
    chassis.driveStraight(4, 1000, {.minSpeed = 35, .earlyExitRange = 1});
    chassis.turnToPoint(-20, 66, 1300, {.forwards = false, .minSpeed = 45, .earlyExitRange = 1, .pidSelector = 2});
    cascade.returnToBottom6V();
    chassis.moveToPoint(-20, 66, 2000, {.forwards = false, .maxSpeed = 55, .minSpeed = 35, .earlyExitRange = 1});
    chassis.waitUntilDone();
    claw.close(skillsGrip);
    pros::delay(500);
    motiontest::chainNextMotion();
    chassis.turnToPoint(-6.5, 50.5, 1000, {.forwards = false, .minSpeed = 45, .earlyExitRange = 1});
    chassis.moveToPoint(-6.5, 50.5, 1000, {.forwards = false, .minSpeed = 45, .earlyExitRange = 1});
    cascade.moveToHeight(26);
    chassis.waitUntilDone();
    cascade.lowerToHeight(15);
    pros::delay(1000); 



    
}

// test / tuning routines
// ---------------------------------------------------------------------------

void pidTuning() {
    if (!motiontest::allowed()) return;
    chassis.setPose(0, 0, 0);
    chassis.turnToPoint(24, 0, 1500, {.forwards = true});
    chassis.moveToPoint(24, 0, 1500, {.forwards = true});
    chassis.turnToPoint(24, 24, 1500, {.forwards = true});
    chassis.moveToPoint(24, 24, 1500, {.forwards = true});
    chassis.turnToPoint(0, 24, 1500, {.forwards = true});
    chassis.moveToPoint(0, 24, 1500, {.forwards = true});
    chassis.turnToPoint(0, 0, 1500, {.forwards = true});
    chassis.moveToPoint(0, 0, 1500, {.forwards = true});
    chassis.turnToHeading(0, 1500);
}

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

// Stretch route: no preload or field pickups. Five trips from the red
// matchloader to the second alliance goal; the loaders supply pin, then 4 combos.
void skillsPursuit() {
    if (!motiontest::allowed()) return;
    startPose(35.25, 0, 90); // Historical first-goal lane, 1.75 in farther from the goal.
    distanceOdom.syncToPods();
    motiontest::asyncMotions(true);
    auto& claw = superstructure.claw();
    auto& cascade = superstructure.cascade();

    // Prep the mechanisms, then take the direct lane to the loader.
    claw.open();
    cascade.returnToBottom6V(1800);

    chassis.moveToPoint(57.8, 0, 1500, {.minSpeed = 22, .earlyExitRange = .55f});
    chassis.waitUntilDone();
    chassis.turnToHeading(0, 1250, {.maxSpeed = 108, .pidSelector = 1});
    chassis.waitUntilDone();

    // Wait for individual actions to finish, but keep running after a miss or timeout.
    for (int trip = 0; trip < 5; ++trip) {
        const double releaseIn = 7 + 6.5 * trip;

        // Back straight into the loader and grab the load.
        chassis.moveToPoint(58.765, -10.95, 1650,
                            {.forwards = false, .maxSpeed = 62, .minSpeed = 16, .earlyExitRange = .5f});
        chassis.waitUntilDone();
        if (!waitAuton(110)) return;
        cascade.waitForHeight(); // Wait for the homing attempt, not a fixed delay.

        claw.close({.liftAssist = false}); // Don't raise inside the loader.
        resetXFromRight();
        resetYFromBack();
        if (!waitAuton(180)) return;

        // Pull the claw clear on a locked line, then hand off at rolling speed
        // to the left arc. There is no stop or pivot at the docking waypoint.
        const auto dock = chassis.getPose();
        motiontest::chainNextMotion();
        chassis.moveToPoint(dock.x, dock.y + 5.25f, 850,
                            {.maxSpeed = 56, .minSpeed = 26, .earlyExitRange = .2f,
                             .clampDistance = false, .chasePoint = false, .lockedHeading = 0});
        chassis.waitUntilDone();
        if (!motiontest::allowed()) return;

        chassis.follow(skills_pursuit_depart_txt, 3.65f, 1750,
                       {.forwards = true, .maxSpeed = 58, .minSpeed = 0, .earlyExitRange = 0});
        cascade.moveToHeight(releaseIn + 2.25, 2200);
        chassis.waitUntilDone();

        // Finish steering on the reverse scoring leg, without a separate turn.
        chassis.follow(skills_pursuit_score_txt, 8.1f, 2400,
                       {.forwards = false, .maxSpeed = 72, .minSpeed = 0, .earlyExitRange = 0});
        chassis.waitUntilDone();
        if (!waitAuton(100)) return;
        cascade.waitForHeight();

        // Lower onto the stack, then release.
        cascade.lowerToHeight(releaseIn, 2000, {.minVoltage = 1.25, .maxVoltage = 3});
        cascade.waitForHeight();
        if (!motiontest::allowed()) return;

        claw.open();
        if (!waitAuton(180)) return;
        if (trip == 4) break;

        // Home the lift while circling back for the next load.
        cascade.returnToBottom6V(2400);
        chassis.follow(skills_pursuit_return_txt, 4.15f, 2300,
                       {.forwards = true, .maxSpeed = 68, .minSpeed = 0, .earlyExitRange = 0});
        chassis.waitUntilDone();
        if (!waitAuton(60)) return;
    }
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
    if (robot::fieldAutonomousEnabled()) superstructure.cascade().runBreakawayTest();
}
void driveMotorBench() {
    motiontest::runDriveMotorBench();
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
    {"PID Tuning", pidTuning},
    {"Skills Pursuit", skillsPursuit},
    {"farSideTwoGoal", farSideTwoGoal}, // copy of Solo AWP; appended so the indices above stay unchanged
    {"farSideCap", farSideCap}, // copy of farSideTwoGoal; appended
    {"farSideTwoPinCap", farSideTwoPinCap}, // copy of farSideCap; appended
    {"Drive Motor Bench", driveMotorBench, false, true}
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
    if (AUTON_LIST[index].fieldOnlyBench && !robot::fieldAutonomousEnabled()) return;
    superstructure.cascade().stop();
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
