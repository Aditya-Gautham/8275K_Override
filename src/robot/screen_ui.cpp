#include "robot/screen_ui.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>

#include "autons.h"
#include "main.h"
#include "pros/error.h"
#include "pros/misc.hpp"
#include "pros/rtos.hpp"
#include "pros/screen.hpp"
#include "robot/config.hpp"
#include "robot/distance_odom.hpp"
#include "robot/field.hpp"
#include "robot/wall_localizer.hpp"
#include "subsystems/cascade.hpp"
#include "subsystems/cascade_config.hpp"
#include "subsystems/claw.hpp"
#include "robot/motion_runner.hpp"
#include "robot/motion_results_view.hpp"
#include "robot/distance_reset_notice.hpp"

namespace ui {

namespace {

// ---------------------------------------------------------------------------
// layout
// ---------------------------------------------------------------------------
constexpr int SCREEN_W = 480, SCREEN_H = 240;
constexpr int TAB_H = 30;

// compare-tab field map (right side, square)
constexpr int MAP_SIZE = 198;
constexpr int MAP_X1 = SCREEN_W - MAP_SIZE - 6;
constexpr int MAP_Y1 = TAB_H + 4;
constexpr int MAP_X2 = MAP_X1 + MAP_SIZE;
constexpr int MAP_Y2 = MAP_Y1 + MAP_SIZE;
constexpr float MAP_SCALE = MAP_SIZE / (2.0f * field::HALF);

constexpr int TRAIL_LEN = 96;

// colors (raw 0xRRGGBB so we don't fight the pros::Color enum)
constexpr uint32_t COL_BG = 0x000000;
constexpr uint32_t COL_PANEL = 0x1a1a1a;
constexpr uint32_t COL_TEXT = 0xffffff;
constexpr uint32_t COL_DIM = 0x808080;
constexpr uint32_t COL_GOOD = 0x30d158;
constexpr uint32_t COL_WARN = 0xffd60a;
constexpr uint32_t COL_BAD = 0xff453a;
constexpr uint32_t COL_PODS = 0x40c8ff; // cyan — pod odometry
constexpr uint32_t COL_DIST = 0xff9f0a; // orange — distance-sensor odometry
constexpr uint32_t COL_FIELD = 0x3a3a3a;
constexpr uint32_t COL_RED = 0xd0342c;
constexpr uint32_t COL_BLUE = 0x2c6fd0;

// ---------------------------------------------------------------------------
// state
// ---------------------------------------------------------------------------
Tab activeTab = TAB_SELECT;
int autonIndex = defaultAutonIndex(); // AUTON_LIST is constant-initialized, so this is safe at static init
bool allianceRed = true;
std::atomic<bool> setupArmed {false}; // ZERO pressed; next routine keeps the tracked pose
bool autonPoseReport = false;
float finalX = 0, finalY = 0, finalHeading = 0;
motion_results_view::Pagination resultsPages; // Protected by uiMutex, no motor commands.
std::atomic<uint32_t> distanceResetRun{0};
distance_reset_notice::Queue distanceResetQueue;
distance_reset_notice::History distanceResetHistory; // UI task owns selection/history.
setup_recorder::AlignmentState alignmentState;
bool alignmentReferenceValid = false, alignmentReferenceLost = false;

struct TrailPoint {
        int16_t x, y;
};

TrailPoint podTrail[TRAIL_LEN], distTrail[TRAIL_LEN];
int trailHead = 0, trailCount = 0;

struct Snapshot {
        bool valid = false;
        lemlib::Pose pods {0, 0, 0};
        lemlib::Pose dist {0, 0, 0};
        float divergence = 0;
};

Snapshot snapshot;
DriveDiagResult diagResult; // last "Drive Diag" run, shown on MOTORS
pros::Mutex uiMutex;

// ---------------------------------------------------------------------------
// helpers
// ---------------------------------------------------------------------------
int mapX(float fieldX) { return MAP_X1 + int((fieldX + field::HALF) * MAP_SCALE); }

int mapY(float fieldY) { return MAP_Y1 + int((field::HALF - fieldY) * MAP_SCALE); }

void pen(uint32_t c) { pros::screen::set_pen(pros::Color(c)); }

void eraser(uint32_t c) { pros::screen::set_eraser(pros::Color(c)); }

bool inRect(int x, int y, int x1, int y1, int x2, int y2) {
    return x >= x1 && x <= x2 && y >= y1 && y <= y2;
}

void label(int x, int y, uint32_t color, const char* fmt, ...) {
    char buf[64];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    pen(color);
    pros::screen::print(pros::E_TEXT_SMALL, x, y, "%s", buf);
}

void button(int x1, int y1, int x2, int y2, uint32_t fill, uint32_t text, const char* caption) {
    pen(fill);
    pros::screen::fill_rect(x1, y1, x2, y2);
    pen(COL_DIM);
    pros::screen::draw_rect(x1, y1, x2, y2);
    const int tx = x1 + ((x2 - x1) - int(strlen(caption)) * 8) / 2;
    label(tx > x1 ? tx : x1 + 4, (y1 + y2) / 2 - 6, text, "%s", caption);
}

// ---------------------------------------------------------------------------
// tab bar
// ---------------------------------------------------------------------------
constexpr int TAB_COUNT = 8;

void drawTabs() {
    static const char* names[TAB_COUNT] = {"SELECT", "CHECK", "MOTORS", "COMPARE", "LIFT", "RESULTS", "RANGE", "ALIGN"};
    for (int i = 0; i < TAB_COUNT; i++) {
        const int x1 = i * (SCREEN_W / TAB_COUNT), x2 = x1 + SCREEN_W / TAB_COUNT - 1;
        button(x1, 0, x2, TAB_H - 1, i == activeTab ? COL_PANEL : COL_BG,
               i == activeTab ? COL_TEXT : COL_DIM, names[i]);
    }
}

// ---------------------------------------------------------------------------
// SELECT tab — 3 x 5 auton grid on the left, alliance toggle on the right, and
// a status strip underneath. Everything stays above the recessed bottom edge
// of the V5 screen (y > ~230), which is hard to press and easy to miss.
// ---------------------------------------------------------------------------
constexpr int BTN_COLS = 3, BTN_ROWS = 5, BTN_W = 128, BTN_H = 30, BTN_GAP = 4;
constexpr int GRID_X = 4, GRID_Y = TAB_H + 8;

// right-side column: alliance toggle, ZERO (setup jig) button, live pose
constexpr int ACT_X1 = GRID_X + BTN_COLS * (BTN_W + BTN_GAP) + 8, ACT_X2 = SCREEN_W - 8;
constexpr int ALLY_Y1 = GRID_Y, ALLY_Y2 = ALLY_Y1 + 40;
constexpr int ZERO_Y1 = ALLY_Y2 + 8, ZERO_Y2 = ZERO_Y1 + 40;
constexpr int RUN_Y1 = ZERO_Y2 + 8, RUN_Y2 = RUN_Y1 + 40;
constexpr int POSE_Y = RUN_Y2 + 6; // three 12 px rows end at 216, above the recessed edge
constexpr uint32_t RUN_HOLD_MS = 1000; // hold RUN this long; a tap does nothing
uint32_t runHoldStart = 0; // millis when a RUN hold began, 0 = not holding

// status strip under the grid
constexpr int STATUS_Y = GRID_Y + BTN_ROWS * (BTN_H + BTN_GAP) + 2;

void autonButtonRect(int i, int& x1, int& y1, int& x2, int& y2) {
    const int col = i % BTN_COLS, row = i / BTN_COLS;
    x1 = GRID_X + col * (BTN_W + BTN_GAP);
    y1 = GRID_Y + row * (BTN_H + BTN_GAP);
    x2 = x1 + BTN_W;
    y2 = y1 + BTN_H;
}

void drawSelect() {
    // the grid holds BTN_COLS * BTN_ROWS routines; anything past that would
    // land on the status strip or off the screen, so it is not drawn
    for (int i = 0; i < std::min(AUTON_COUNT, BTN_COLS * BTN_ROWS); i++) {
        int x1, y1, x2, y2;
        autonButtonRect(i, x1, y1, x2, y2);
        const bool sel = i == autonIndex;
        button(x1, y1, x2, y2, sel ? (allianceRed ? COL_RED : COL_BLUE) : COL_PANEL,
               sel ? COL_TEXT : COL_DIM, AUTON_LIST[i].name);
    }
    button(ACT_X1, ALLY_Y1, ACT_X2, ALLY_Y2, allianceRed ? COL_RED : COL_BLUE, COL_TEXT,
           allianceRed ? "RED" : "BLUE");
    // ZERO: seed the pose from the setup jig; ARMED until a routine consumes it
    const bool armed = setupArmed.load();
    button(ACT_X1, ZERO_Y1, ACT_X2, ZERO_Y2, armed ? COL_GOOD : COL_PANEL,
           DRIVER_SETUP_ALIGNMENT ? COL_DIM : armed ? 0x000000 : COL_TEXT,
           DRIVER_SETUP_ALIGNMENT ? "LOCKED" : armed ? "ARMED" : "ZERO");
    // RUN / STOP: the no-field way to run the selected routine (hold 1 s).
    // With a field connected the field starts autonomous, so the button is dim.
    const bool running = robot::testAutonActive();
    if (!cfg::SCREEN_RUN_ENABLED) {
        // feature switched off in config.hpp: no button, nothing to hold
    } else if (DRIVER_SETUP_ALIGNMENT) {
        button(ACT_X1, RUN_Y1, ACT_X2, RUN_Y2, COL_PANEL, COL_DIM, "LOCKED");
    } else if (running) {
        button(ACT_X1, RUN_Y1, ACT_X2, RUN_Y2, COL_BAD, COL_TEXT, "STOP");
    } else if (pros::competition::is_connected()) {
        button(ACT_X1, RUN_Y1, ACT_X2, RUN_Y2, COL_PANEL, COL_DIM, "FIELD");
    } else if (runHoldStart != 0) {
        button(ACT_X1, RUN_Y1, ACT_X2, RUN_Y2, COL_WARN, 0x000000, "HOLD");
    } else {
        button(ACT_X1, RUN_Y1, ACT_X2, RUN_Y2, COL_GOOD, 0x000000, "RUN");
    }
    // live tracked pose (heading already IMU-scale corrected by odometry) so
    // the pushed-in start can be checked against the tiles
    if (robot::odometryReady()) {
        const lemlib::Pose p = chassis.getPose();
        const float h = std::fmod(std::fmod(p.theta, 360.0f) + 360.0f, 360.0f);
        label(ACT_X1, POSE_Y, COL_TEXT, "X%+6.1f", p.x);
        label(ACT_X1, POSE_Y + 12, COL_TEXT, "Y%+6.1f", p.y);
        label(ACT_X1, POSE_Y + 24, COL_TEXT, "H%6.1f", h);
    } else {
        label(ACT_X1, POSE_Y, COL_WARN, "NO ODOM");
    }
    label(GRID_X, STATUS_Y, running ? COL_WARN : COL_DIM, "8275K");
    label(GRID_X + 80, STATUS_Y, COL_TEXT, "%s%s%s  -  %s%s", running ? "RUN " : "",
          COMP_LOCK_AUTON ? "LOCKED " : "", AUTON_LIST[autonIndex].name,
          allianceRed ? "RED" : "BLUE", armed ? "  |  start: tracked pose" : "");
}

void touchSelect(int x, int y) {
    // while a test run is going, STOP is the only live control on this tab
    if (robot::testAutonActive()) {
        if (inRect(x, y, ACT_X1, RUN_Y1, ACT_X2, RUN_Y2)) robot::stopTestAuton();
        return;
    }
    if (!DRIVER_SETUP_ALIGNMENT && cfg::SCREEN_RUN_ENABLED && inRect(x, y, ACT_X1, RUN_Y1, ACT_X2, RUN_Y2)) {
        if (!pros::competition::is_connected()) runHoldStart = pros::millis(); // see holdSelect()
        return;
    }
    for (int i = 0; i < std::min(AUTON_COUNT, BTN_COLS * BTN_ROWS); i++) {
        int x1, y1, x2, y2;
        autonButtonRect(i, x1, y1, x2, y2);
        if (inRect(x, y, x1, y1, x2, y2)) {
            if (!COMP_LOCK_AUTON) autonIndex = i; // locked: taps do nothing (robot/competition.hpp)
            return;
        }
    }
    if (inRect(x, y, ACT_X1, ALLY_Y1, ACT_X2, ALLY_Y2)) allianceRed = !allianceRed;
    if (inRect(x, y, ACT_X1, ZERO_Y1, ACT_X2, ZERO_Y2)) {
        if (DRIVER_SETUP_ALIGNMENT) return; // R5 takes its reference once; do not mix the old jig frame.
        // robot sits in the setup jig: tracking center at cfg::SETUP_CENTER_*,
        // facing cfg::SETUP_HEADING. Both estimators restart from there.
        chassis.setPose(cfg::SETUP_CENTER_X, cfg::SETUP_CENTER_Y, cfg::SETUP_HEADING);
        distanceOdom.syncToPods();
        chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST); // easy to push out of the jig
        setupArmed.store(true);
    }
}

/** Called every tick while the screen is held: fires RUN once the finger has
 * stayed on the button for RUN_HOLD_MS. Sliding off or lifting cancels. */
void holdSelect(bool pressed, int x, int y) {
    if (DRIVER_SETUP_ALIGNMENT) { runHoldStart = 0; return; }
    if (runHoldStart == 0) return;
    if (!pressed || !inRect(x, y, ACT_X1, RUN_Y1, ACT_X2, RUN_Y2)) {
        runHoldStart = 0;
        return;
    }
    if (pros::millis() - runHoldStart >= RUN_HOLD_MS) {
        runHoldStart = 0;
        robot::startTestAuton();
    }
}

// ---------------------------------------------------------------------------
// Cascade + raw odometry LCD rows; display only, no motion or prediction.
// ---------------------------------------------------------------------------
void controllerUiTick() {
    // One row per 100 ms UI tick; every row has a stable purpose.
    // Rotation is continuous startup-zeroed degrees, never wrapped to 0-360.
    static int line = 0;
    if (robot::driverEnabled())
        autonPoseReport = false; // Restore normal driver diagnostics.
    if (autonPoseReport) {
        char report[21];
        if (line == 0) snprintf(report, sizeof(report), "End H: %.2f deg", finalHeading);
        else if (line == 1) snprintf(report, sizeof(report), "End X: %.2f in", finalX);
        else snprintf(report, sizeof(report), "End Y: %.2f in", finalY);
        controller.print(line, 0, "%-20s", report);
        line = (line + 1) % 3;
        return;
    }
    const auto lift = cascade_bringup::status();
    char buf[21];
    switch (line) {
        case 0:
            if (lift.encoder.heightValid && std::isfinite(lift.encoder.heightIn))
                snprintf(buf, sizeof(buf), "Height: %.2fin", lift.encoder.heightIn);
            else snprintf(buf, sizeof(buf), "Height: UNKNOWN");
            break;
        case 1:
            if (lift.encoder.referenceValid && std::isfinite(lift.encoder.externalDegrees))
                snprintf(buf, sizeof(buf), "Angle: %+.1fdeg", lift.encoder.externalDegrees);
            else snprintf(buf, sizeof(buf), "Angle: UNKNOWN");
            break;
        default:
            {
                const auto pose = chassis.getPose();
                if (!robot::odometryReady() || !std::isfinite(pose.x) ||
                    !std::isfinite(pose.y) || !std::isfinite(pose.theta))
                    snprintf(buf, sizeof(buf), "ODOM UNAVAILABLE");
                else if ((pros::millis() / 3000) % 2 == 0)
                    snprintf(buf, sizeof(buf), "O X%.1f Y%.1f", pose.x, pose.y);
                else
                    snprintf(buf, sizeof(buf), "O H%+.1fdeg", pose.theta);
            }
            break;
    }
    // Pad short readings so previous text/digits cannot remain on the LCD.
    controller.print(line, 0, "%-20s", buf);
    line = (line + 1) % 3;
}

// ---------------------------------------------------------------------------
// PREMATCH tab — one-glance go/no-go before queuing. Green = fine, yellow =
// look at it (doesn't block GO), red = fix it. Left column: sensors the auton
// trusts. Right column: power + motors. Thresholds live right here.
// ---------------------------------------------------------------------------
constexpr double BATT_BAD = 50, BATT_WARN = 80; // %
constexpr double TEMP_BAD = 55, TEMP_WARN = 45; // C — V5 motors throttle at 55
constexpr int CTRL_BATT_WARN = 30; // %

enum Check { CHECK_OK, CHECK_WARN, CHECK_BAD };

struct Prematch {
        int rows[2] = {0, 0}; // next free row per column
        int warns = 0, bads = 0;
        char firstBad[24] = "";
};

Check level(double value, double bad, double warn, bool higherIsBetter) {
    if (higherIsBetter) return value < bad ? CHECK_BAD : (value < warn ? CHECK_WARN : CHECK_OK);
    return value >= bad ? CHECK_BAD : (value >= warn ? CHECK_WARN : CHECK_OK);
}

void checkRow(Prematch& pm, int col, Check check, const char* name, const char* detail) {
    const int x = 8 + col * 238, y = TAB_H + 35 + pm.rows[col]++ * 16;
    const uint32_t color = check == CHECK_OK ? COL_GOOD : (check == CHECK_WARN ? COL_WARN : COL_BAD);
    pen(color);
    pros::screen::fill_circle(x + 6, y + 6, 6);
    label(x + 20, y, COL_TEXT, "%s", name);
    label(x + 108, y, check == CHECK_OK ? COL_DIM : color, "%s", detail);
    if (check == CHECK_WARN) pm.warns++;
    if (check == CHECK_BAD && pm.bads++ == 0) snprintf(pm.firstBad, sizeof(pm.firstBad), "%s", name);
}

void drawPrematch() {
    Prematch pm;
    char name[24], detail[32];

    // what we're about to run — the thing most often wrong in the queue line
    pen(allianceRed ? COL_RED : COL_BLUE);
    pros::screen::fill_rect(8, TAB_H + 6, SCREEN_W - 8, TAB_H + 30);
    label(16, TAB_H + 12, COL_TEXT, "%s  -  %s alliance", AUTON_LIST[autonIndex].name,
          allianceRed ? "RED" : "BLUE");

    // ---- left column: sensors ----
    // "raw" is the unscaled total rotation: spin 10 turns and copy it into
    // cfg::IMU_DEG_PER_10_TURNS. "hdg" is the corrected heading everything uses.
    // Two rows: the left column is 16 characters wide after the name, so
    // "hdg 123.4 raw 36000" on one row ran under the Battery row next to it.
    const double raw = imu.get_rotation();
    const bool imuOk = !imu.is_calibrating() && std::isfinite(raw);
    if (imu.is_calibrating()) snprintf(detail, sizeof(detail), "calibrating...");
    else if (!imuOk) snprintf(detail, sizeof(detail), "NOT DETECTED");
    else snprintf(detail, sizeof(detail), "raw %.0f", raw);
    checkRow(pm, 0, imuOk ? CHECK_OK : CHECK_BAD, "IMU", detail);
    if (imuOk) {
        // scaled = raw * IMU_SCALE, unwrapped: after 10 real turns it should
        // read 3600 even though raw does not
        snprintf(detail, sizeof(detail), "%.0f (x%.4f)", raw * cfg::IMU_SCALE, cfg::IMU_SCALE);
        checkRow(pm, 0, CHECK_OK, "Scaled", detail);
        snprintf(detail, sizeof(detail), "%.1f deg",
                 std::fmod(std::fmod(raw * cfg::IMU_SCALE, 360.0) + 360.0, 360.0));
        checkRow(pm, 0, CHECK_OK, "Heading", detail);
    }

    if (cfg::PODS_INSTALLED) {
        const bool vOk = verticalEnc.is_installed(), hOk = horizontalEnc.is_installed();
        checkRow(pm, 0, vOk ? CHECK_OK : CHECK_BAD, "Vert pod", vOk ? "ok" : "NOT DETECTED");
        checkRow(pm, 0, hOk ? CHECK_OK : CHECK_BAD, "Horiz pod", hOk ? "ok" : "NOT DETECTED");
    } else {
        checkRow(pm, 0, CHECK_WARN, "Pods", "off: motor odom");
    }

    bool anyDistance = false;
    for (int i = 0; i < cfg::DS_COUNT; i++) anyDistance |= cfg::DISTANCE_SENSORS[i].port != 0;
    if (!anyDistance) checkRow(pm, 0, CHECK_OK, "Dist F/B/L/R", "disabled");
    for (int i = 0; i < cfg::DS_COUNT && anyDistance; i++) {
        snprintf(name, sizeof(name), "Dist %s", cfg::DISTANCE_SENSOR_NAMES[i]);
        if (cfg::DISTANCE_SENSORS[i].port == 0) {
            checkRow(pm, 0, CHECK_OK, name, "disabled");
            continue;
        }
        const int32_t mm = robot::distanceSensor(i)->get_distance();
        if (mm == PROS_ERR) snprintf(detail, sizeof(detail), "NOT DETECTED");
        else if (mm >= 9999) snprintf(detail, sizeof(detail), "no object");
        else snprintf(detail, sizeof(detail), "%.1f in", mm / 25.4);
        checkRow(pm, 0, mm == PROS_ERR ? CHECK_BAD : CHECK_OK, name, detail);
    }

    const auto lift = cascade_bringup::status();
    if (lift.encoder.referenceValid) snprintf(detail, sizeof(detail), "%+.0f deg", lift.encoder.externalDegrees);
    else snprintf(detail, sizeof(detail), "%s", cascade_bringup::referenceName(lift.encoder.reference));
    checkRow(pm, 0, lift.encoder.referenceValid ? CHECK_OK : CHECK_WARN, "P10 delta", detail);

    // ---- right column: power + motors ----
    const double batt = pros::battery::get_capacity();
    snprintf(detail, sizeof(detail), "%.0f%%", batt);
    checkRow(pm, 1, level(batt, BATT_BAD, BATT_WARN, true), "Battery", detail);

    int driveTotal = 0, driveAlive = 0;
    double hottest = 0;
    for (pros::MotorGroup* side : {&leftMotors, &rightMotors})
        for (double t : side->get_temperature_all()) {
            driveTotal++;
            if (!std::isfinite(t)) continue;
            driveAlive++;
            hottest = std::max(hottest, t);
        }
    snprintf(detail, sizeof(detail), "%d/%d plugged in", driveAlive, driveTotal);
    checkRow(pm, 1, driveAlive == driveTotal ? CHECK_OK : CHECK_BAD, "Drive", detail);
    snprintf(detail, sizeof(detail), "hottest %.0f C", hottest);
    checkRow(pm, 1, level(hottest, TEMP_BAD, TEMP_WARN, false), "Drive temp", detail);

    int cascadeAlive = 0;
    for (bool connected : lift.motorConnected) if (connected) ++cascadeAlive;
    snprintf(detail, sizeof(detail), "%d/3 connected", cascadeAlive);
    checkRow(pm, 1, cascadeAlive == 3 ? CHECK_OK : CHECK_BAD, "Cascade", detail);
    checkRow(pm, 1, CHECK_WARN, "Lift height", "not calibrated");
    checkRow(pm, 1, robot::navigationReady() ? CHECK_OK : CHECK_WARN,
             "Navigation", robot::navigationReady() ? "ready" : "not calibrated");

    // controller: only a warning — field control can still run the auton
    if (controller.is_connected()) {
        const int ctrlBatt = controller.get_battery_capacity();
        snprintf(detail, sizeof(detail), "%d%%", ctrlBatt);
        checkRow(pm, 1, ctrlBatt < CTRL_BATT_WARN ? CHECK_WARN : CHECK_OK, "Controller", detail);
    } else {
        checkRow(pm, 1, CHECK_WARN, "Controller", "not connected");
    }

    // ---- verdict ----
    char verdict[56];
    if (pm.bads > 0) snprintf(verdict, sizeof(verdict), "NO-GO: %s  (%d to fix)", pm.firstBad, pm.bads);
    else if (pm.warns > 0) snprintf(verdict, sizeof(verdict), "GO  -  %d warning%s", pm.warns, pm.warns > 1 ? "s" : "");
    else snprintf(verdict, sizeof(verdict), "GO");
    pen(pm.bads > 0 ? COL_BAD : (pm.warns > 0 ? COL_WARN : COL_GOOD));
    pros::screen::fill_rect(8, SCREEN_H - 34, SCREEN_W - 8, SCREEN_H - 6);
    label(16, SCREEN_H - 26, 0x000000, "%s", verdict);
}

// ---------------------------------------------------------------------------
// MOTORS tab — live per-motor data + last Drive Diag result
// ---------------------------------------------------------------------------

/** one live motor row — name, rpm, mA, C (units are in the column header) */
void motorRow(int x, int y, const char* name, bool is55W, double vel, int32_t cur, double temp) {
    const bool ok = cur != PROS_ERR && std::isfinite(vel);
    pen(ok ? COL_GOOD : COL_BAD);
    pros::screen::fill_circle(x + 6, y + 6, 5);
    if (!ok) label(x + 18, y, COL_BAD, "%-7s UNPLUGGED", name);
    else label(x + 18, y, is55W ? COL_WARN : COL_TEXT, "%-7s %5.0f %5ld %3.0f", name, vel, long(cur), temp);
}

void drawMotors() {
    const std::vector<double> lv = leftMotors.get_actual_velocity_all();
    const std::vector<double> rv = rightMotors.get_actual_velocity_all();
    const std::vector<std::int32_t> lc = leftMotors.get_current_draw_all();
    const std::vector<std::int32_t> rc = rightMotors.get_current_draw_all();
    const std::vector<double> lt = leftMotors.get_temperature_all();
    const std::vector<double> rt = rightMotors.get_temperature_all();

    // two columns (LEFT at x=6, RIGHT at x=246), each 23 characters wide, so
    // neither can run into the other
    static const char* posName[3] = {"front", "mid", "back"};
    constexpr int COL_L = 6, COL_R = 246, ROW = 16;
    int y = TAB_H + 6;
    label(COL_L + 18, y, COL_TEXT, "%-7s %5s %5s %3s", "LEFT", "rpm", "mA", "C");
    label(COL_R + 18, y, COL_TEXT, "%-7s %5s %5s %3s", "RIGHT", "rpm", "mA", "C");
    y += ROW;
    for (int i = 0; i < 3; i++) {
        if (i < (int)lv.size()) motorRow(COL_L, y, posName[i], i == 1, lv[i], lc[i], lt[i]);
        if (i < (int)rv.size()) motorRow(COL_R, y, posName[i], i == 1, rv[i], rc[i], rt[i]);
        y += ROW;
    }
    y += 2;
    label(COL_L, y, COL_DIM, "ports L %d/%d/%d  R %d/%d/%d   yellow = 5.5W mid (odd scale)",
          std::abs(cfg::LEFT_MOTOR_PORTS[0]), std::abs(cfg::LEFT_MOTOR_PORTS[1]),
          std::abs(cfg::LEFT_MOTOR_PORTS[2]), std::abs(cfg::RIGHT_MOTOR_PORTS[0]),
          std::abs(cfg::RIGHT_MOTOR_PORTS[1]), std::abs(cfg::RIGHT_MOTOR_PORTS[2]));
    y += ROW + 2;

    if (!diagResult.valid) {
        label(COL_L, y, COL_DIM, "Run the 'Drive Diag' auton for the straight-line test:");
        y += 15;
        label(COL_L, y, COL_DIM, "it pushes forward 2s and measures every motor + IMU drift.");
        return;
    }

    // Drive Diag block: header, side averages, drift, three per-motor rows,
    // then at most two hints — everything lands above y = 240
    const DriveDiagResult& d = diagResult;
    label(COL_L, y, COL_TEXT, "DRIVE DIAG  (straight push, 11W avgs)");
    y += ROW;
    const float mismatch = d.avgVelLeft - d.avgVelRight;
    label(COL_L, y, std::fabs(mismatch) > 15 ? COL_BAD : COL_GOOD, "L %4.0frpm  R %4.0frpm  (L-R %+4.0f)",
          d.avgVelLeft, d.avgVelRight, mismatch);
    y += ROW;
    label(COL_L, y, std::fabs(d.headingDriftDegPerSec) > 2 ? COL_BAD : COL_GOOD,
          "heading drift %+5.1f deg/s (%s)", d.headingDriftDegPerSec,
          d.headingDriftDegPerSec < -0.5f ? "veers LEFT"
                                          : (d.headingDriftDegPerSec > 0.5f ? "veers RIGHT" : "straight"));
    y += ROW;
    for (int i = 0; i < 3; i++) {
        label(COL_L, y, COL_DIM, "L-%-5s %4.0frpm %5.0fmA   R-%-5s %4.0frpm %5.0fmA", posName[i],
              d.velLeft[i], d.curLeft[i], posName[i], d.velRight[i], d.curRight[i]);
        y += 14;
    }
    // simple automated hints (first two only — the rest would be off-screen)
    y += 2;
    int hints = 0;
    auto hint = [&](uint32_t color, const char* fmt, const char* arg) {
        if (hints++ >= 2) return;
        label(COL_L, y, color, fmt, arg);
        y += 14;
    };
    // a motor is suspect if it barely moves, or spins against its own side.
    // references are the 11W side averages (the 5.5W scale differently).
    const float magL = std::fabs(d.avgVelLeft), magR = std::fabs(d.avgVelRight);
    for (int i = 0; i < 3 && (magL > 1 || magR > 1); i++) {
        char m[16];
        snprintf(m, sizeof(m), "L-%s", posName[i]);
        if (magL > 1 && std::fabs(d.velLeft[i]) < 0.2f * magL)
            hint(COL_BAD, "HINT: %s barely moving — dead/loose?", m);
        else if (d.velLeft[i] * d.avgVelLeft < 0)
            hint(COL_BAD, "HINT: %s spinning BACKWARD — reversed?", m);
        snprintf(m, sizeof(m), "R-%s", posName[i]);
        if (magR > 1 && std::fabs(d.velRight[i]) < 0.2f * magR)
            hint(COL_BAD, "HINT: %s barely moving — dead/loose?", m);
        else if (d.velRight[i] * d.avgVelRight < 0)
            hint(COL_BAD, "HINT: %s spinning BACKWARD — reversed?", m);
    }
    if (std::fabs(mismatch) > 15)
        hint(COL_WARN, "HINT: %s side slower at equal voltage -> check friction there",
             mismatch < 0 ? "LEFT" : "RIGHT");
}

// ---------------------------------------------------------------------------
// COMPARE tab
// ---------------------------------------------------------------------------
void drawFieldMap(const lemlib::Pose& pods, const lemlib::Pose& dist) {
    // frame + tiles
    pen(COL_FIELD);
    pros::screen::draw_rect(MAP_X1, MAP_Y1, MAP_X2, MAP_Y2);
    // quadrant diagonals + midfield diamond (visual reference only)
    pros::screen::draw_line(MAP_X1, MAP_Y1, MAP_X2, MAP_Y2);
    pros::screen::draw_line(MAP_X1, MAP_Y2, MAP_X2, MAP_Y1);
    const int md = int(field::MIDFIELD_HALF_DIAG * MAP_SCALE);
    const int cx = mapX(0), cy = mapY(0);
    pros::screen::draw_line(cx - md, cy, cx, cy - md);
    pros::screen::draw_line(cx, cy - md, cx + md, cy);
    pros::screen::draw_line(cx + md, cy, cx, cy + md);
    pros::screen::draw_line(cx, cy + md, cx - md, cy);
    // toggles: bands centered on each wall
    pen(COL_WARN);
    const int th = int(field::TOGGLE_HALF_LENGTH * MAP_SCALE);
    pros::screen::draw_line(cx - th, MAP_Y1, cx + th, MAP_Y1);
    pros::screen::draw_line(cx - th, MAP_Y2, cx + th, MAP_Y2);
    pros::screen::draw_line(MAP_X1, cy - th, MAP_X1, cy + th);
    pros::screen::draw_line(MAP_X2, cy - th, MAP_X2, cy + th);
    // goals
    pen(COL_FIELD);
    for (const field::Goal& g : field::GOALS)
        pros::screen::draw_circle(mapX(g.x), mapY(g.y), std::max(2, int(g.radius * MAP_SCALE)));

    // trails
    for (int i = 0; i < trailCount; i++) {
        pen(COL_PODS);
        pros::screen::draw_pixel(podTrail[i].x, podTrail[i].y);
        pen(COL_DIST);
        pros::screen::draw_pixel(distTrail[i].x, distTrail[i].y);
    }

    // robots: circle + heading tick
    auto glyph = [](const lemlib::Pose& p, uint32_t color) {
        const int rx = mapX(p.x), ry = mapY(p.y);
        const float th = p.theta * float(M_PI) / 180.0f;
        pen(color);
        pros::screen::draw_circle(rx, ry, 5);
        pros::screen::draw_line(rx, ry, rx + int(9 * std::sin(th)), ry - int(9 * std::cos(th)));
    };
    glyph(pods, COL_PODS);
    glyph(dist, COL_DIST);
}

// compare-tab buttons (left panel bottom)
constexpr int CB_Y1 = SCREEN_H - 40, CB_Y2 = SCREEN_H - 12;
constexpr int CB_W = 72, CB_GAP = 6, CB_X = 6;

void drawCompare() {
    if (!robot::navigationReady()) {
        if (robot::odometryReady()) {
            const auto p = chassis.getPose();
            label(8, 50, COL_WARN, "RAW ODOMETRY - DISPLAY ONLY");
            label(8, 80, COL_TEXT, "Raw X: %+.3f in    Y: %+.3f in", p.x, p.y);
            label(8, 110, COL_TEXT, "Heading: %+.1f deg (continuous)", p.theta);
            label(8, 140, COL_DIM, "Offsets: vertical %.2f | horizontal %.2f in",
                  cfg::VERTICAL_POD_OFFSET, cfg::HORIZONTAL_POD_OFFSET);
            label(8, 170, COL_DIM, "No spin test. No startup/driver autonomous launch.");
            return;
        }
        label(8, 50, COL_WARN, "ODOMETRY NOT CALIBRATED FOR REBUILT ROBOT");
        label(8, 75, COL_TEXT, "IMU P2 | vertical pod P6 | horizontal pod P5");
        label(8, 100, COL_DIM, "Enter measured geometry and verify pod signs first.");
        label(8, 125, COL_DIM, "Wall range ports/mounts also remain unconfigured.");
        return;
    }
    const lemlib::Pose pods = chassis.getPose();
    const lemlib::Pose dist = distanceOdom.getPose();
    const DistanceOdom::Divergence div = distanceOdom.getDivergence();

    // push trails
    if (trailCount < TRAIL_LEN) trailCount++;
    podTrail[trailHead] = {int16_t(mapX(pods.x)), int16_t(mapY(pods.y))};
    distTrail[trailHead] = {int16_t(mapX(dist.x)), int16_t(mapY(dist.y))};
    trailHead = (trailHead + 1) % TRAIL_LEN;

    drawFieldMap(pods, dist);

    // left panel numbers
    int y = TAB_H + 6;
    label(6, y, COL_PODS, "PODS %6.1f %6.1f %5.1f", pods.x, pods.y, pods.theta);
    y += 16;
    label(6, y, COL_DIST, "DIST %6.1f %6.1f %5.1f", dist.x, dist.y, dist.theta);
    y += 20;
    label(6, y, div.dist > 3 ? COL_BAD : (div.dist > 1.5f ? COL_WARN : COL_GOOD),
          "delta %4.1f\"  max %4.1f\"", div.dist, div.maxDist);
    y += 16;
    label(6, y, COL_TEXT, "rms %4.2f\"  conf +/-%3.1f\"", div.rms, std::sqrt(distanceOdom.getVariance()));
    y += 20;

    // per-sensor rows: name, status/last reading, acceptance %
    for (int i = 0; i < cfg::DS_COUNT; i++) {
        const DistanceOdom::SensorDiag d = distanceOdom.getDiag(i);
        const float pct = d.nAttempted ? 100.0f * d.nAccepted / d.nAttempted : 0;
        uint32_t c = COL_DIM;
        char status[16];
        if (d.obs.status == wallloc::Status::Disabled) {
            snprintf(status, sizeof(status), "--");
        } else if (!d.obs.ok()) {
            snprintf(status, sizeof(status), "%s", wallloc::statusLabel(d.obs.status));
            c = COL_WARN;
        } else if (!d.accepted) {
            snprintf(status, sizeof(status), "OUT %+.1f", d.innovation);
            c = COL_BAD;
        } else {
            snprintf(status, sizeof(status), "%5.1f\"", d.obs.measured);
            c = COL_GOOD;
        }
        label(6, y, c, "%s %-9s %3.0f%%", cfg::DISTANCE_SENSOR_NAMES[i], status, pct);
        y += 15;
    }

    // snapshot (two short lines: ends above the buttons, left of the map)
    if (snapshot.valid) {
        y += 4;
        label(6, y, COL_TEXT, "SNAP d=%.1f\"", snapshot.divergence);
        label(6 + 104, y, COL_PODS, "P %.1f, %.1f", snapshot.pods.x, snapshot.pods.y);
        y += 14;
        label(6 + 104, y, COL_DIST, "D %.1f, %.1f", snapshot.dist.x, snapshot.dist.y);
    }

    static const char* caps[3] = {"SYNC", "RST", "SNAP"};
    for (int i = 0; i < 3; i++) {
        const int x1 = CB_X + i * (CB_W + CB_GAP);
        button(x1, CB_Y1, x1 + CB_W, CB_Y2, COL_PANEL, COL_TEXT, caps[i]);
    }
}

void touchCompare(int x, int y) {
    if (!robot::navigationReady()) return;
    if (y < CB_Y1 || y > CB_Y2) return;
    for (int i = 0; i < 3; i++) {
        const int x1 = CB_X + i * (CB_W + CB_GAP);
        if (!inRect(x, y, x1, CB_Y1, x1 + CB_W, CB_Y2)) continue;
        if (i == 0) { // SYNC: put both estimators at the same pose, restart stats
            distanceOdom.syncToPods();
            distanceOdom.resetStats();
            trailCount = 0;
            trailHead = 0;
        } else if (i == 1) { // RST: clear stats + trails only
            distanceOdom.resetStats();
            trailCount = 0;
            trailHead = 0;
        } else { // SNAP
            takeSnapshot();
        }
        return;
    }
}

// Read-only calibration panel; the cascade adapter is the only motor owner.
void drawCascade() {
    const auto lift = cascade_bringup::status();
    label(8, 40, COL_TEXT, "8275K | Claw H cmd: %s (B)",
          manualClaw.position() == robot::subsystems::ClawPosition::Open ? "OPEN" : "CLOSED");
    for (unsigned i = 0; i < 3; ++i)
        label(8, 62 + i * 18, lift.motorConnected[i] ? COL_GOOD : COL_BAD,
              "P%d  %dRPM  %s  %s  %+.1fV", cascade_bringup::motorPorts[i],
              cascade_bringup::cartridgeRpm[i], lift.control.reversed[i] ? "REV" : "FWD",
              lift.motorConnected[i] ? "connected" : "missing", lift.control.commandMv[i] / 1000.0);
    auto angle = [](int y, const char* name, double value) {
        if (std::isfinite(value)) label(8, y, COL_TEXT, "%s: %+.1f deg", name, value);
        else label(8, y, COL_WARN, "%s: UNKNOWN", name);
    };
    angle(120, "P10 continuous input", lift.rawInputDegrees);
    angle(137, "Input change from startup", lift.encoder.externalDegrees);
    angle(154, "Output equivalent (input / 2)", lift.relativeOutputDegrees);
    if (lift.encoder.heightValid)
        label(8, 171, COL_TEXT, "Height: %.2f in | extension: %+.2f in",
              lift.encoder.heightIn, lift.encoder.extensionIn);
    else label(8, 171, COL_WARN, "Height: UNKNOWN | extension: UNKNOWN");
    if (lift.encoder.speedValid)
        label(8, 191, COL_TEXT, "Reference: %s | speed: %+.2f in/s",
              cascade_bringup::referenceName(lift.encoder.reference), lift.encoder.speedIps);
    else label(8, 191, COL_WARN, "Reference: %s | speed: UNKNOWN",
               cascade_bringup::referenceName(lift.encoder.reference));
    label(8, 207, COL_TEXT, "R1 %s: %s | %.1f +/-%.1f in", lift.returnHomeQuick ? "QUICK" : "FULL",
          cascade_home::phaseName(lift.returnHome.phase),
          cascade_bringup::returnHomeConfig.targetHeightIn, cascade_bringup::returnHomeConfig.toleranceIn);
    if (robot::autonomousEnabled() && lift.autonomousStartRejected)
        label(8, 223, COL_BAD, "Auton lift: START REJECTED (drive independent)");
    else if (robot::autonomousEnabled() && lift.autonomousHeight.phase != cascade_home::Phase::Idle)
        label(8, 223, COL_TEXT, "Auton lift %.1f in: %s", lift.autonomousTargetIn,
              lift.autonomousHeight.active() ? "POSITIONING" : cascade_home::phaseName(lift.autonomousHeight.phase));
    else label(8, 223, COL_DIM, "L1/L2: manual/cancel | B: claw | R1: home");
}

void drawResults() {
    // Copy once; formatting/rendering never holds the motion state lock.
    const auto report = motiontest::results();
    label(6, 36, COL_TEXT, "%.32s | run %lu", report.name[0] ? report.name : "No test yet",
          static_cast<unsigned long>(report.run));
    constexpr int perPage = motion_results_view::perPage;
    resultsPages.sync(report.run,report.count,report.running,report.active);
    const int pages=resultsPages.pages(),page=resultsPages.page();
    label(motion_results_view::numberX,50,COL_DIM,"#");
    label(motion_results_view::motionX,50,COL_DIM,"Motion");
    label(motion_results_view::targetX,50,COL_DIM,"Target / locked side");
    label(motion_results_view::statusX,50,COL_DIM,"Status");
    for (int i = page * perPage; i < std::min(report.count, (page + 1) * perPage); ++i) {
        const auto& r = report.rows[i];
        const auto row = motion_results_view::format(r);
        auto color = COL_DIM;
        switch(row.tone) {
            case motion_results_view::Tone::Running: color=COL_BLUE;break;
            case motion_results_view::Tone::Good: color=COL_GOOD;break;
            case motion_results_view::Tone::Timeout: color=COL_WARN;break;
            case motion_results_view::Tone::Fault: color=COL_BAD;break;
            default: break;
        }
        int y = motion_results_view::rowY + (i % perPage) * motion_results_view::rowHeight;
        pen(COL_PANEL); pros::screen::fill_rect(3, y - 1, 477, y + motion_results_view::rowHeight - 2);
        label(motion_results_view::numberX,y,color,"%02d",i+1);
        label(motion_results_view::motionX,y,color,"%s",row.motion);
        label(motion_results_view::targetX,y,color,"%s",row.target);
        label(motion_results_view::statusX,y,color,"%s",row.status);
    }
    pen(COL_DIM); pros::screen::draw_line(3,175,477,175);
    const auto* reset=distanceResetHistory.selected();
    if(reset) {
        const auto row=distance_reset_notice::format(*reset);
        const auto color=reset->rejections?COL_WARN:COL_GOOD;
        label(6,motion_results_view::resetTop,COL_TEXT,"RESET %d/%d",
              distanceResetHistory.index()+distanceResetHistory.omitted()+1,
              distanceResetHistory.count()+distanceResetHistory.omitted());
        label(110,motion_results_view::resetTop,color,"%.29s%s",row.status,
              std::strlen(row.status)>29?"...":"");
        label(6,motion_results_view::resetPairsY,COL_TEXT,"%s in",row.pairs);
        button(motion_results_view::resetPreviousLeft,motion_results_view::resetTop,
               motion_results_view::resetPreviousRight,motion_results_view::resetBottom,
               COL_PANEL,distanceResetHistory.index()>0?COL_TEXT:COL_DIM,"<");
        button(motion_results_view::resetNextLeft,motion_results_view::resetTop,
               motion_results_view::resetNextRight,motion_results_view::resetBottom,
               COL_PANEL,distanceResetHistory.index()+1<distanceResetHistory.count()?COL_TEXT:COL_DIM,">");
    } else {
        label(6,motion_results_view::resetTop,COL_DIM,"Distance resets: none yet");
        label(6,motion_results_view::resetPairsY,COL_DIM,"XY = position; d = applied correction (in)");
    }
    button(motion_results_view::previousLeft,motion_results_view::pagerTop,
           motion_results_view::previousRight,motion_results_view::pagerBottom,
           COL_PANEL,page>0?COL_TEXT:COL_DIM,"PREV");
    label(motion_results_view::pageLabelX,218,COL_TEXT,"%d/%d",page+1,pages);
    button(motion_results_view::nextLeft,motion_results_view::pagerTop,
           motion_results_view::nextRight,motion_results_view::pagerBottom,
           COL_PANEL,page+1<pages?COL_TEXT:COL_DIM,"NEXT");
    if(!report.handoffFault && (distanceResetQueue.dropped() || distanceResetHistory.omitted())) {
        label(6,218,COL_WARN,"Reset log lost:%lu old:%d",
              static_cast<unsigned long>(distanceResetQueue.dropped()),distanceResetHistory.omitted());
        return;
    }
    if ((std::strcmp(report.name, "Elims Opener") == 0 ||
         std::strcmp(report.name, "Solo AWP") == 0) && !report.handoffFault) {
        const auto lift = cascade_bringup::status();
        const auto phase = lift.autonomousHeight.phase;
        const char* state = lift.autonomousStartRejected ? "START REJECTED" :
            lift.autonomousHeight.active() ? "POSITIONING" : cascade_home::phaseName(phase);
        auto color = COL_DIM;
        if (lift.autonomousStartRejected || phase == cascade_home::Phase::SensorFault || phase == cascade_home::Phase::Overshot) color = COL_BAD;
        else if (phase == cascade_home::Phase::TimedOut) color = COL_WARN;
        else if (phase == cascade_home::Phase::Completed) color = COL_GOOD;
        else if (lift.autonomousHeight.active()) color = COL_BLUE;
        label(6, 218, color, "Lift: %.25s",state); // Diagnostic does not gate drive.
        return;
    }
    label(6, 218, report.handoffFault ? COL_BAD : COL_DIM, "%s",
          report.handoffFault ? "HANDOFF FAULT: driver blocked" : "GOOD = configured exit");
}

void touchResults(int x,int y) {
    const auto report=motiontest::results();
    resultsPages.sync(report.run,report.count,report.running,report.active);
    if(inRect(x,y,motion_results_view::previousLeft,motion_results_view::pagerTop,
              motion_results_view::previousRight,motion_results_view::pagerBottom)) resultsPages.move(-1);
    else if(inRect(x,y,motion_results_view::nextLeft,motion_results_view::pagerTop,
                   motion_results_view::nextRight,motion_results_view::pagerBottom)) resultsPages.move(1);
    else if(inRect(x,y,motion_results_view::resetPreviousLeft,motion_results_view::resetTop,
                   motion_results_view::resetPreviousRight,motion_results_view::resetBottom)) distanceResetHistory.move(-1);
    else if(inRect(x,y,motion_results_view::resetNextLeft,motion_results_view::resetTop,
                   motion_results_view::resetNextRight,motion_results_view::resetBottom)) distanceResetHistory.move(1);
}

// ---------------------------------------------------------------------------
// RANGE tab — distance-sensor mount check. Read-only.
//
// How to use: put the robot square to a flat wall with its TRACKING CENTER a
// measured distance D from the wall, facing one sensor at it. "ctr" is the
// center-to-wall distance the current mount offsets imply from the reading;
// it should equal D. If it is off by d inches, that sensor's mount x/y (along
// its beam) is off by d. With odometry up, "obs" is what wall_localizer would
// write to the pose from that reading and "pose" is the matching axis now.
// ---------------------------------------------------------------------------
void drawRange() {
    int y = TAB_H + 6;
    label(6, y, COL_DIM, "sensor  port  reading  conf   ctr->wall   obs / pose");
    y += 18;
    const bool odom = robot::odometryReady();
    const lemlib::Pose pose = odom ? chassis.getPose() : lemlib::Pose(0, 0, 0);
    for (int i = 0; i < cfg::DS_COUNT; i++) {
        const cfg::DistanceMount& m = cfg::DISTANCE_SENSORS[i];
        pros::Distance* sensor = robot::distanceSensor(i);
        if (m.port == 0 || sensor == nullptr) {
            label(6, y, COL_DIM, "%-6s   --   set port in config.hpp DISTANCE_SENSORS", cfg::DISTANCE_SENSOR_NAMES[i]);
            y += 18;
            continue;
        }
        const int32_t mm = sensor->get_distance();
        const int32_t conf = sensor->get_confidence();
        if (mm == PROS_ERR) {
            label(6, y, COL_BAD, "%-6s  %2d   NOT DETECTED", cfg::DISTANCE_SENSOR_NAMES[i], m.port);
            y += 18;
            continue;
        }
        const float in = mm / 25.4f;
        // mount offset projected onto the beam: beam unit = (sin a, cos a) in
        // the robot frame (+x right, +y forward, a = CW from forward)
        const float a = m.angle * float(M_PI) / 180.0f;
        const float alongBeam = m.x * std::sin(a) + m.y * std::cos(a);
        const float ctr = in + alongBeam;
        char obs[28] = "odom off";
        uint32_t color = COL_TEXT;
        if (odom) {
            const wallloc::Observation o =
                wallloc::observe(m, sensor, pose.x, pose.y, pose.theta, cfg::RESET_MAX_INCIDENCE);
            if (o.ok()) {
                const float now = o.isX ? pose.x : pose.y;
                snprintf(obs, sizeof(obs), "%c %+6.1f / %+6.1f", o.isX ? 'X' : 'Y', o.value, now);
                color = std::fabs(o.value - now) > 1.5f ? COL_WARN : COL_GOOD;
            } else {
                snprintf(obs, sizeof(obs), "%s", wallloc::statusLabel(o.status));
                color = COL_DIM;
            }
        }
        if (mm >= 9999) {
            label(6, y, COL_DIM, "%-6s  %2d   no object", cfg::DISTANCE_SENSOR_NAMES[i], m.port);
        } else {
            label(6, y, color, "%-6s  %2d   %5.1f in  %3ld   %6.1f in   %s", cfg::DISTANCE_SENSOR_NAMES[i],
                  m.port, in, long(conf), ctr, obs);
        }
        y += 18;
    }
    y += 6;
    label(6, y, COL_DIM, "mounts (x right, y fwd, angle CW):");
    y += 16;
    for (int i = 0; i < cfg::DS_COUNT; i++) {
        const cfg::DistanceMount& m = cfg::DISTANCE_SENSORS[i];
        label(6 + (i % 2) * 238, y, COL_DIM, "%s x%+.2f y%+.2f a%3.0f h%.1f", cfg::DISTANCE_SENSOR_NAMES[i],
              m.x, m.y, m.angle, m.height);
        if (i % 2) y += 15;
    }
    y += 4;
    label(6, y, COL_DIM, "Square to a wall, center D in away: ctr should equal D.");
}

// ---------------------------------------------------------------------------
// task
// ---------------------------------------------------------------------------
void drawAlignment() {
    if (!DRIVER_SETUP_ALIGNMENT) {
        label(8, 45, COL_WARN, "Setup alignment disabled - normal driver active.");
        return;
    }
    const auto& state = alignmentState;
    const bool driver = robot::driverEnabled();
    const bool aligned = driver && alignmentReferenceValid && state.aligned;
    const auto now = pros::millis();
    const auto fill = aligned ? (uint32_t(now - state.alignedAtMs) < 200 ? COL_GOOD : 0x17632C) :
                      driver && alignmentReferenceValid && state.allInRange ? 0x805900 : 0x7A2020;
    pen(fill); pros::screen::fill_rect(4, 34, 475, 57);
    label(10, 39, COL_TEXT, "%s", !driver ? "ENTER DRIVER CONTROL - ALIGNMENT ONLY" :
          alignmentReferenceLost ? "TRACKING LOST - RESTART AT REFERENCE" :
          !alignmentReferenceValid ? "WAITING FOR IMU + TWO PODS" :
          aligned ? "ALIGNED - DRIVE LOCKED" : state.allInRange ? "IN RANGE - HOLD STILL" : "PUSH ROBOT TO TARGET");
    label(8, 63, COL_DIM, "Start: (-6.25, -16), 180 deg | joystick OFF");
    label(8, 82, COL_DIM, "CHECK"); label(140, 82, COL_DIM, "CURRENT");
    label(249, 82, COL_DIM, "TARGET"); label(358, 82, COL_DIM, "ERROR");
    const char* names[] = {"X (in)", "Y (in)", "Heading deg", "Front mm"};
    for (int i = 0; i < 4; ++i) {
        const auto& check = state.checks[i]; const int y = 102 + 24*i;
        const bool usable = driver && (i < 3 ? alignmentReferenceValid :
            std::isfinite(check.current) && check.current >= 20 && check.current <= 2000);
        const auto color = usable && check.within ? COL_GOOD : COL_BAD;
        pen(COL_PANEL); pros::screen::fill_rect(4, y-2, 475, y+18);
        label(8, y, color, "%s", names[i]);
        if (usable) {
            label(140, y, color, "%+.2f", check.current);
            label(358, y, color, "%+.2f", check.error);
        } else { label(140, y, color, "--"); label(358, y, color, "--"); }
        const auto target = setup_recorder::alignmentTarget;
        const double targets[] = {target.x, target.y, target.heading, target.frontMm};
        label(249, y, COL_TEXT, "%+.2f", targets[i]);
    }
    label(8, 204, COL_DIM, "+/-0.5in XY | +/-1deg | +/-10mm | hold 0.5s");
    label(8, 223, COL_WARN, "DRIVE LOCKED | mechanism buttons still active");
}

void uiTask() {
    bool wasPressed = false;
    while (true) {
        // Drain even when another tab is visible. No device reads or motion here.
        distanceResetHistory.sync(distanceResetRun.load(std::memory_order_acquire));
        distance_reset_notice::Event reset;
        for(unsigned i=0;i<distance_reset_notice::Queue::capacity && distanceResetQueue.pop(reset);++i) {
            distanceResetHistory.sync(distanceResetRun.load(std::memory_order_acquire));
            distanceResetHistory.append(reset);
        }
        // touch handling (rising edge only)
        const pros::screen_touch_status_s_t touch = pros::screen::touch_status();
        const bool pressed = touch.touch_status == pros::E_TOUCH_PRESSED ||
                             touch.touch_status == pros::E_TOUCH_HELD;
        if (pressed && !wasPressed) {
            uiMutex.take(TIMEOUT_MAX);
            if (touch.y < TAB_H) {
                const int tab = touch.x / (SCREEN_W / TAB_COUNT);
                activeTab = Tab(tab < 0 ? 0 : (tab >= TAB_COUNT ? TAB_COUNT - 1 : tab));
            } else if (activeTab == TAB_SELECT) {
                // lock the selector once the match is running
                if (!pros::competition::is_connected() || pros::competition::is_disabled())
                    touchSelect(touch.x, touch.y);
            } else if (activeTab == TAB_COMPARE) {
                touchCompare(touch.x, touch.y);
            } else if (activeTab == TAB_RESULTS) {
                touchResults(touch.x,touch.y); // Read-only pagination, including after disable.
            }
            uiMutex.give();
        }
        wasPressed = pressed;
        if (activeTab == TAB_SELECT) {
            uiMutex.take(TIMEOUT_MAX);
            holdSelect(pressed, touch.x, touch.y);
            uiMutex.give();
        } else {
            runHoldStart = 0;
        }

        // Controller status only; digital shortcuts are reserved for future macros.
        uiMutex.take(TIMEOUT_MAX);
        controllerUiTick();
        uiMutex.give();

        // redraw
        uiMutex.take(TIMEOUT_MAX);
        eraser(COL_BG);
        pros::screen::erase();
        drawTabs();
        switch (activeTab) {
            case TAB_SELECT: drawSelect(); break;
            case TAB_PREMATCH: drawPrematch(); break;
            case TAB_MOTORS: drawMotors(); break;
            case TAB_COMPARE: drawCompare(); break;
            case TAB_CASCADE: drawCascade(); break;
            case TAB_RESULTS: drawResults(); break;
            case TAB_RANGE: drawRange(); break;
            case TAB_ALIGN: drawAlignment(); break;
        }
        uiMutex.give();

        pros::delay(100);
    }
}

} // namespace

void start() {
    static pros::Task* task = nullptr;
    if (task == nullptr) task = new pros::Task(uiTask, TASK_PRIORITY_DEFAULT, 32768, "screen-ui");
}

void setTab(Tab tab) {
    uiMutex.take(TIMEOUT_MAX);
    activeTab = tab;
    uiMutex.give();
}

void updateAlignment(const setup_recorder::AlignmentState& state, bool referenceValid, bool referenceLost) {
    uiMutex.take(TIMEOUT_MAX);
    alignmentState = state;
    alignmentReferenceValid = referenceValid; alignmentReferenceLost = referenceLost;
    uiMutex.give();
}

void reportAutonPose(float x, float y, float heading) {
    uiMutex.take(TIMEOUT_MAX);
    finalX = x; finalY = y; finalHeading = heading;
    autonPoseReport = true;
    uiMutex.give();
}

void clearAutonPoseReport() {
    uiMutex.take(TIMEOUT_MAX);
    autonPoseReport = false;
    uiMutex.give();
}

void beginDistanceResetRun(uint32_t run) {
    distanceResetRun.store(run,std::memory_order_release);
}

void reportDistanceReset(const wallloc::ResetReport& report,
                         float beforeX, float beforeY, float afterX, float afterY,
                         bool acceptX, bool acceptY, bool rejectX, bool rejectY) {
    distance_reset_notice::Event event;
    event.run=distanceResetRun.load(std::memory_order_acquire);
    event.x=afterX; event.y=afterY;
    event.dx=afterX - beforeX; event.dy=afterY - beforeY;
    event.acceptedAxes=(acceptX?1:0)|(acceptY?2:0);
    event.rejections=distance_reset_notice::encode(report,rejectX,rejectY);
    distanceResetQueue.publish(event);
}

int selectedAutonIndex() { return COMP_LOCK_AUTON ? defaultAutonIndex() : autonIndex; }

bool setupPoseArmed() { return setupArmed.load(); }

void clearSetupPose() { setupArmed.store(false); }

bool isRedAlliance() { return allianceRed; }


void takeSnapshot() {
    snapshot.pods = chassis.getPose();
    snapshot.dist = distanceOdom.getPose();
    const DistanceOdom::Divergence div = distanceOdom.getDivergence();
    snapshot.divergence = div.dist;
    snapshot.valid = true;
}

void publishDriveDiag(const DriveDiagResult& result) {
    uiMutex.take(TIMEOUT_MAX);
    diagResult = result;
    uiMutex.give();
}

} // namespace ui
