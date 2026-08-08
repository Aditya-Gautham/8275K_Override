#include "autons.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "main.h"
#include "pros/rtos.hpp"
#include "robot/distance_odom.hpp"
#include "robot/screen_ui.hpp"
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
    chassis.setPose(0, 0, 0);
    distanceOdom.syncToPods();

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
    distanceOdom.syncToPods();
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

    const double h1 = imu.get_rotation();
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
    const double h2 = imu.get_rotation();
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


// ---------------------------------------------------------------------------
// PID auto-tuners (P + D only, kI = 0)
// ---------------------------------------------------------------------------
// Both tuners drive the REAL motions (turnToHeading via chassis.angularPID,
// moveToPoint via setLateralGains), measure every attempt (overshoot, settle
// time, residual, ringing), and ladder P up until it bounces, then D. Every
// attempt streams one TUNE/LTUNE line over USB (`pros terminal`); the winner
// is applied live + printed as BEST, then must be committed to main.cpp.

namespace {

/** wrap a degree difference into [-180, 180) */
float wrapDeg(float a) {
    a = std::fmod(a + 180.0f, 360.0f);
    if (a < 0) a += 360.0f;
    return a - 180.0f;
}

/** measurement of one test motion (units: deg for turns, inches for moves) */
struct TestScore {
        float overshoot = 0; // driven past the target
        float residual = 0; // error left at the end
        int settleMs = -1; // time until it stayed within the band (-1 = never)
        int oscillations = 0; // extra error sign flips after the first
        float score = 0; // lower = better
};

constexpr int STEP_MS = 10;

/** score a sampled error trace: overshoot, ringing, terminal settle, residual */
TestScore analyze(const float* err, int n, float band, float approachSign) {
    TestScore s;
    int firstCross = -1;
    for (int i = 0; i < n; i++) {
        s.overshoot = std::fmax(s.overshoot, -err[i] * approachSign);
        if (i > 0 && err[i] != 0 && err[i - 1] != 0 && (err[i] > 0) != (err[i - 1] > 0)) {
            if (firstCross < 0) firstCross = i;
            else s.oscillations++;
        }
    }
    // settled = the terminal stretch inside the band, if it lasted >= 300ms
    int settleIdx = n;
    while (settleIdx > 0 && std::fabs(err[settleIdx - 1]) < band) settleIdx--;
    if (settleIdx <= n - 300 / STEP_MS) s.settleMs = settleIdx * STEP_MS;
    for (int i = n - 20; i < n; i++) s.residual += std::fabs(err[i]) / 20.0f;

    s.score = (s.settleMs >= 0 ? s.settleMs : n * STEP_MS + 900) +
              500.0f * std::fmax(0.0f, s.overshoot - band) + 400.0f * s.residual +
              250.0f * s.oscillations;
    return s;
}

/** one 90-degree turn with the current chassis.angularPID, fully measured */
TestScore measureTurn(float targetDeg) {
    constexpr int N = 2600 / STEP_MS; // window > the 2000ms turn timeout
    static float err[N]; // static: one tuner runs at a time, keep stack small

    const float startErr = wrapDeg(targetDeg - chassis.getPose().theta);
    const float approachSign = startErr >= 0 ? 1.0f : -1.0f;

    chassis.turnToHeading(targetDeg, 2000); // async; we sample while it runs
    for (int i = 0; i < N; i++) {
        err[i] = wrapDeg(targetDeg - chassis.getPose().theta);
        pros::delay(STEP_MS);
    }
    chassis.waitUntilDone();
    return analyze(err, N, 1.2f, approachSign); // 1.2 deg settle band
}

/** one straight move of `dist` inches (sign = direction) along the current
 * heading, driven by the real moveToPoint and measured as 1-D path progress */
TestScore measureMove(float dist) {
    constexpr int N = 3200 / STEP_MS; // window > the 2500ms move timeout
    static float err[N];

    const lemlib::Pose start = chassis.getPose();
    const float th = start.theta * float(M_PI) / 180.0f;
    const float dx = std::sin(th), dy = std::cos(th);
    const float approachSign = dist >= 0 ? 1.0f : -1.0f;

    chassis.moveToPoint(start.x + dx * dist, start.y + dy * dist, 2500, {.forwards = dist >= 0});
    for (int i = 0; i < N; i++) {
        const lemlib::Pose p = chassis.getPose();
        const float progress = (p.x - start.x) * dx + (p.y - start.y) * dy;
        err[i] = dist - progress;
        pros::delay(STEP_MS);
    }
    chassis.waitUntilDone();
    return analyze(err, N, 0.5f, approachSign); // half-inch settle band
}

struct CandResult {
        float score, overshoot;
        int oscillations;
};

CandResult summarize(const char* tag, float p, float d, const TestScore& a, const TestScore& b) {
    CandResult r;
    r.score = (a.score + b.score) / 2;
    r.overshoot = std::fmax(a.overshoot, b.overshoot);
    r.oscillations = std::max(a.oscillations, b.oscillations);
    printf("%s kP=%.2f kD=%.1f | os %.2f/%.2f settle %d/%d res %.2f/%.2f osc %d/%d -> score %.0f\n",
           tag, p, d, a.overshoot, b.overshoot, a.settleMs, b.settleMs, a.residual, b.residual,
           a.oscillations, b.oscillations, r.score);
    fflush(stdout);
    return r;
}

/** test one angular (kP, kD): out 90 and back, averaged; ends at baseTheta */
CandResult tryGains(float p, float d, float baseTheta) {
    chassis.angularPID.setGains(p, 0, d);
    const TestScore a = measureTurn(baseTheta + 90);
    pros::delay(250);
    const TestScore b = measureTurn(baseTheta);
    pros::delay(250);
    return summarize("TUNE", p, d, a, b);
}

/** test one lateral (kP, kD): 24 inches out and back, averaged */
CandResult tryLateralGains(float p, float d) {
    chassis.setLateralGains(p, d);
    const TestScore a = measureMove(24);
    pros::delay(300);
    const TestScore b = measureMove(-24);
    pros::delay(300);
    return summarize("LTUNE", p, d, a, b);
}

} // namespace

void tuneAngular() {
    printf("TUNE START angular auto-tune (P/D, 90 deg turns)\n");
    fflush(stdout);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD); // match auton conditions
    const float base = chassis.getPose().theta;

    // Phase 1 — P ladder at a known-stable baseline damping (raising P at
    // D=0 just trips the overshoot guard on the first rung). First entry is
    // the current champion, so a new winner must actually beat it.
    constexpr float D_BASE = 4;
    const float pLadder[] = {1.38f, 1.55f, 1.75f, 1.95f, 2.2f};
    float bestP = pLadder[0], bestScore = 1e9f;
    for (float p : pLadder) {
        const CandResult r = tryGains(p, D_BASE, base);
        if (r.score < bestScore) {
            bestScore = r.score;
            bestP = p;
        }
        if (r.overshoot >= 3.0f || r.oscillations >= 2) break; // ringing — stop climbing
    }

    // Phase 2 — D ladder at the best P (D_BASE already covered in phase 1).
    float bestD = D_BASE;
    int worseStreak = 0;
    for (float d : {5.5f, 7.0f, 9.0f}) {
        const CandResult r = tryGains(bestP, d, base);
        if (r.score < bestScore) {
            bestScore = r.score;
            bestD = d;
            worseStreak = 0;
        } else if (++worseStreak >= 2) break; // past the sweet spot
    }

    // Phase 3 — nudge kP around the winner in case D moved the optimum.
    const float refineBase = bestP;
    for (float p : {refineBase * 1.1f, refineBase * 0.9f}) {
        const CandResult r = tryGains(p, bestD, base);
        if (r.score < bestScore) {
            bestScore = r.score;
            bestP = p;
        }
    }

    chassis.angularPID.setGains(bestP, 0, bestD); // leave the winner active
    printf("TUNE BEST kP=%.2f kD=%.1f score=%.0f  << copy into angularController in main.cpp\n",
           bestP, bestD, bestScore);
    fflush(stdout);
    char verdict[28];
    snprintf(verdict, sizeof(verdict), "ANG P%.2f D%.1f s%.0f", bestP, bestD, bestScore);
    ui::publishTuneResult(verdict); // survives on screen even if no USB listener
    controller.rumble("...");
}

void tuneLateral() {
    printf("LTUNE START lateral auto-tune (P/D, 24 inch moves)\n");
    fflush(stdout);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD); // match auton conditions

    // Phase 1 — P ladder at stable baseline damping. Pass-1 result (6.38)
    // seeds the ladder: every rung below it improved monotonically with zero
    // overshoot, so this pass climbs until the bounce point actually appears.
    constexpr float D_BASE = 4;
    const float pLadder[] = {6.38f, 7.3f, 8.4f, 9.7f, 11.2f};
    float bestP = pLadder[0], bestScore = 1e9f;
    for (float p : pLadder) {
        const CandResult r = tryLateralGains(p, D_BASE);
        if (r.score < bestScore) {
            bestScore = r.score;
            bestP = p;
        }
        if (r.overshoot >= 2.5f || r.oscillations >= 2) break; // bouncing — stop climbing
    }

    // Phase 2 — D around the baseline (low rung first: this drivetrain has
    // stalled when overdamped in every angular test).
    float bestD = D_BASE;
    int worseStreak = 0;
    for (float d : {2.5f, 6.0f, 8.0f, 11.0f}) {
        const CandResult r = tryLateralGains(bestP, d);
        if (r.score < bestScore) {
            bestScore = r.score;
            bestD = d;
            worseStreak = 0;
        } else if (++worseStreak >= 2) break; // past the sweet spot
    }

    // Phase 3 — nudge kP around the winner.
    const float refineBase = bestP;
    for (float p : {refineBase * 1.1f, refineBase * 0.9f}) {
        const CandResult r = tryLateralGains(p, bestD);
        if (r.score < bestScore) {
            bestScore = r.score;
            bestP = p;
        }
    }

    chassis.setLateralGains(bestP, bestD); // leave the winner active
    printf("LTUNE BEST kP=%.2f kD=%.1f score=%.0f  << copy into linearController in main.cpp\n",
           bestP, bestD, bestScore);
    fflush(stdout);
    char verdict[28];
    snprintf(verdict, sizeof(verdict), "LAT P%.2f D%.1f s%.0f", bestP, bestD, bestScore);
    ui::publishTuneResult(verdict); // survives on screen even if no USB listener
    controller.rumble("...");
}

void autonNone() {}

// ---------------------------------------------------------------------------
// selector registry — order = button order on the SELECT tab
// ---------------------------------------------------------------------------

const AutonRoutine AUTON_LIST[] = {
    {"Solo AWP", soloAWP},
    {"Left Qual", leftQual},
    {"Right Qual", rightQual},
    {"Skills", skills},
    {"Compare Drive", compareDrive},
    {"Drive Diag", driveDiag},
    {"Tune Lateral", tuneLateral},
    {"Tune Angular", tuneAngular},
    {"None", autonNone},
};

const int AUTON_COUNT = sizeof(AUTON_LIST) / sizeof(AUTON_LIST[0]);
