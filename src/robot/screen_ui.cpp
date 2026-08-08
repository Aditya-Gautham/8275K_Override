#include "robot/screen_ui.hpp"

#include <algorithm>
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

namespace ui {

namespace {

// ---------------------------------------------------------------------------
// layout
// ---------------------------------------------------------------------------
constexpr int SCREEN_W = 480, SCREEN_H = 272;
constexpr int TAB_H = 30;

// compare-tab field map (right side, square)
constexpr int MAP_SIZE = 232;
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
int autonIndex = 0;
bool allianceRed = true;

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
void drawTabs() {
    static const char* names[3] = {"SELECT", "HEALTH", "COMPARE"};
    for (int i = 0; i < 3; i++) {
        const int x1 = i * (SCREEN_W / 3), x2 = x1 + SCREEN_W / 3 - 1;
        button(x1, 0, x2, TAB_H - 1, i == activeTab ? COL_PANEL : COL_BG,
               i == activeTab ? COL_TEXT : COL_DIM, names[i]);
    }
}

// ---------------------------------------------------------------------------
// SELECT tab
// ---------------------------------------------------------------------------
constexpr int BTN_W = 225, BTN_H = 36, BTN_GAP = 6;

void autonButtonRect(int i, int& x1, int& y1, int& x2, int& y2) {
    const int col = i % 2, row = i / 2;
    x1 = 8 + col * (BTN_W + BTN_GAP + 8);
    y1 = TAB_H + 8 + row * (BTN_H + BTN_GAP);
    x2 = x1 + BTN_W;
    y2 = y1 + BTN_H;
}

void drawSelect() {
    for (int i = 0; i < AUTON_COUNT; i++) {
        int x1, y1, x2, y2;
        autonButtonRect(i, x1, y1, x2, y2);
        const bool sel = i == autonIndex;
        button(x1, y1, x2, y2, sel ? (allianceRed ? COL_RED : COL_BLUE) : COL_PANEL,
               sel ? COL_TEXT : COL_DIM, AUTON_LIST[i].name);
    }
    // alliance toggle across the bottom
    button(8, SCREEN_H - 40, SCREEN_W - 8, SCREEN_H - 6, allianceRed ? COL_RED : COL_BLUE,
           COL_TEXT, allianceRed ? "ALLIANCE: RED  (tap to switch)" : "ALLIANCE: BLUE  (tap to switch)");
}

void touchSelect(int x, int y) {
    for (int i = 0; i < AUTON_COUNT; i++) {
        int x1, y1, x2, y2;
        autonButtonRect(i, x1, y1, x2, y2);
        if (inRect(x, y, x1, y1, x2, y2)) {
            autonIndex = i;
            return;
        }
    }
    if (inRect(x, y, 8, SCREEN_H - 40, SCREEN_W - 8, SCREEN_H - 6)) allianceRed = !allianceRed;
}

// ---------------------------------------------------------------------------
// HEALTH tab
// ---------------------------------------------------------------------------
void healthRow(int row, bool ok, const char* name, const char* detail) {
    const int y = TAB_H + 10 + row * 24;
    pen(ok ? COL_GOOD : COL_BAD);
    pros::screen::fill_circle(16, y + 7, 7);
    label(32, y, COL_TEXT, "%s", name);
    label(200, y, ok ? COL_DIM : COL_BAD, "%s", detail);
}

void drawHealth() {
    int row = 0;
    bool allOk = true;
    char detail[48];

    // IMU
    const double rot = imu.get_rotation();
    const bool imuOk = !imu.is_calibrating() && rot != PROS_ERR_F && !std::isinf(rot) && !std::isnan(rot);
    snprintf(detail, sizeof(detail), imu.is_calibrating() ? "calibrating..." : "rot %.1f deg", rot);
    char imuName[24];
    snprintf(imuName, sizeof(imuName), "IMU (port %d)", cfg::IMU_PORT);
    healthRow(row++, imuOk, imuName, detail);
    allOk &= imuOk;

    // pods
    const bool vOk = verticalEnc.is_installed();
    healthRow(row++, vOk, "Vertical pod", vOk ? "installed" : "NOT DETECTED");
    allOk &= vOk;
    const bool hOk = horizontalEnc.is_installed();
    healthRow(row++, hOk, "Horizontal pod", hOk ? "installed" : "NOT DETECTED");
    allOk &= hOk;

    // distance sensors
    for (int i = 0; i < cfg::DS_COUNT; i++) {
        char name[32];
        snprintf(name, sizeof(name), "Distance %s (port %d)", cfg::DISTANCE_SENSOR_NAMES[i],
                 cfg::DISTANCE_SENSORS[i].port);
        if (cfg::DISTANCE_SENSORS[i].port == 0) {
            healthRow(row++, true, name, "disabled in config");
            continue;
        }
        const int32_t mm = robot::distanceSensor(i)->get_distance();
        const bool dsOk = mm != PROS_ERR;
        snprintf(detail, sizeof(detail), dsOk ? (mm >= 9999 ? "no object" : "%ld mm") : "NOT DETECTED",
                 long(mm));
        healthRow(row++, dsOk, name, detail);
        allOk &= dsOk;
    }

    // battery
    const double cap = pros::battery::get_capacity();
    const bool battOk = cap >= 40;
    snprintf(detail, sizeof(detail), "%.0f%%", cap);
    healthRow(row++, battOk, "Battery", detail);

    pen(allOk ? COL_GOOD : COL_BAD);
    pros::screen::fill_rect(8, SCREEN_H - 36, SCREEN_W - 8, SCREEN_H - 6);
    label(16, SCREEN_H - 30, 0x000000, allOk ? "ALL SYSTEMS GO" : "FIX FAILURES BEFORE QUEUING");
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
constexpr int CB_Y1 = SCREEN_H - 38, CB_Y2 = SCREEN_H - 8;
constexpr int CB_W = 72, CB_GAP = 6, CB_X = 6;

void drawCompare() {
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

    // snapshot row
    if (snapshot.valid) {
        y += 4;
        label(6, y, COL_TEXT, "SNAP d=%.1f\"", snapshot.divergence);
        y += 14;
        label(6, y, COL_PODS, "P %5.1f %5.1f", snapshot.pods.x, snapshot.pods.y);
        y += 14;
        label(6, y, COL_DIST, "D %5.1f %5.1f", snapshot.dist.x, snapshot.dist.y);
    }

    static const char* caps[3] = {"SYNC", "RST", "SNAP"};
    for (int i = 0; i < 3; i++) {
        const int x1 = CB_X + i * (CB_W + CB_GAP);
        button(x1, CB_Y1, x1 + CB_W, CB_Y2, COL_PANEL, COL_TEXT, caps[i]);
    }
}

void touchCompare(int x, int y) {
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

// ---------------------------------------------------------------------------
// task
// ---------------------------------------------------------------------------
void uiTask() {
    bool wasPressed = false;
    while (true) {
        // touch handling (rising edge only)
        const pros::screen_touch_status_s_t touch = pros::screen::touch_status();
        const bool pressed = touch.touch_status == pros::E_TOUCH_PRESSED ||
                             touch.touch_status == pros::E_TOUCH_HELD;
        if (pressed && !wasPressed) {
            uiMutex.take(TIMEOUT_MAX);
            if (touch.y < TAB_H) {
                const int tab = touch.x / (SCREEN_W / 3);
                activeTab = Tab(tab < 0 ? 0 : (tab > 2 ? 2 : tab));
            } else if (activeTab == TAB_SELECT) {
                // lock the selector once the match is running
                if (!pros::competition::is_connected() || pros::competition::is_disabled())
                    touchSelect(touch.x, touch.y);
            } else if (activeTab == TAB_COMPARE) {
                touchCompare(touch.x, touch.y);
            }
            uiMutex.give();
        }
        wasPressed = pressed;

        // redraw
        uiMutex.take(TIMEOUT_MAX);
        eraser(COL_BG);
        pros::screen::erase();
        drawTabs();
        switch (activeTab) {
            case TAB_SELECT: drawSelect(); break;
            case TAB_HEALTH: drawHealth(); break;
            case TAB_COMPARE: drawCompare(); break;
        }
        uiMutex.give();

        pros::delay(100);
    }
}

} // namespace

void start() {
    static pros::Task* task = nullptr;
    if (task == nullptr) task = new pros::Task(uiTask, "screen-ui");
}

void setTab(Tab tab) {
    uiMutex.take(TIMEOUT_MAX);
    activeTab = tab;
    uiMutex.give();
}

int selectedAutonIndex() { return autonIndex; }

bool isRedAlliance() { return allianceRed; }

void takeSnapshot() {
    snapshot.pods = chassis.getPose();
    snapshot.dist = distanceOdom.getPose();
    const DistanceOdom::Divergence div = distanceOdom.getDivergence();
    snapshot.divergence = div.dist;
    snapshot.valid = true;
}

} // namespace ui
