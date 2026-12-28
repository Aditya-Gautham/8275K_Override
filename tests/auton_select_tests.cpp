#include <algorithm>
#include <array>
#include <atomic>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstring>

constexpr int SCREEN_W = 480, TAB_H = 30;
constexpr uint32_t COL_BG = 0, COL_PANEL = 1, COL_WARN = 2, COL_RED = 3, COL_BLUE = 4;
constexpr uint32_t COL_TEXT = 5, COL_DIM = 6, COL_GOOD = 7, COL_BAD = 8;
constexpr int AUTON_COUNT = 26;
constexpr bool DRIVER_SETUP_ALIGNMENT = false;
bool COMP_LOCK_AUTON = false;
struct Auton { const char* name; bool fieldOnlyBench; };
constexpr auto AUTON_LIST = [] {
    std::array<Auton, AUTON_COUNT> routes{};
    routes.fill({"Route", false});
    routes[24] = {"farSideTwoPinCap", false};
    routes[25] = {"Drive Motor Bench", true};
    return routes;
}();
int defaultAutonIndex() { return 24; }
std::atomic<int> autonIndex{defaultAutonIndex()};
std::atomic<bool> allianceRed{false}, setupArmed{false};
int selectedAutonIndex() { return COMP_LOCK_AUTON ? defaultAutonIndex() : autonIndex.load(); }

namespace cfg {
constexpr bool SCREEN_RUN_ENABLED = true;
constexpr int SETUP_CENTER_X = 0, SETUP_CENTER_Y = 0, SETUP_HEADING = 0;
}
namespace pros {
constexpr int E_MOTOR_BRAKE_COAST = 0;
uint32_t now = 100;
uint32_t millis() { return now; }
namespace competition { bool is_connected() { return false; } }
}
namespace robot {
bool running = false;
int runs = 0, stops = 0;
bool testAutonActive() { return running; }
void startTestAuton() { ++runs; }
void stopTestAuton() { ++stops; }
bool odometryReady() { return false; }
}
namespace lemlib { struct Pose { float x, y, theta; }; }
struct {
    void setPose(float, float, float) {}
    void setBrakeMode(int) {}
    lemlib::Pose getPose() { return {}; }
} chassis;
struct { void syncToPods() {} } distanceOdom;
bool inRect(int x, int y, int x1, int y1, int x2, int y2) {
    return x >= x1 && x <= x2 && y >= y1 && y <= y2;
}
const char* runButton = nullptr;
void button(int x1, int y1, int x2, int y2, uint32_t, uint32_t, const char* text) {
    assert(x1 >= 0 && y1 >= TAB_H && x2 < SCREEN_W && y2 < 230);
    if (x1 >= 400 && y1 >= 130) runButton = text;
}
void label(int, int y, uint32_t, const char*, ...) { assert(y < 230); }

#include "auton_select_under_test.inc"

void selectCell(int slot) {
    int x1, y1, x2, y2;
    autonButtonRect(slot, x1, y1, x2, y2);
    touchSelect(x1 + 1, y1 + 1);
}

int main() {
    assert(selectPages() == 2);
    assert(selectPage == 1 && selectedAutonIndex() == 24);
    touchSelect(SELECT_NEXT_X1 + 1, SELECT_PAGER_TOP + 1);
    assert(selectPage == 1 && selectedAutonIndex() == 24);
    touchSelect(GRID_X + 1, SELECT_PAGER_TOP + 1);
    touchSelect(GRID_X + 1, SELECT_PAGER_TOP + 1);
    assert(selectPage == 0 && selectedAutonIndex() == 24); // Browsing never changes the route.
    drawSelect();
    for (int i = 0; i < AUTON_COUNT; ++i) {
        if (i == SELECT_PER_PAGE) touchSelect(SELECT_NEXT_X1 + 1, SELECT_PAGER_TOP + 1);
        selectCell(i % SELECT_PER_PAGE);
        assert(selectedAutonIndex() == i);
    }
    selectCell(14); // Empty cell on the last page must do nothing.
    assert(selectedAutonIndex() == 25);
    drawSelect();
    assert(std::strcmp(runButton, "SWITCH") == 0);
    touchSelect(ACT_X1 + 1, RUN_Y1 + 1);
    pros::now += RUN_HOLD_MS;
    holdSelect(true, ACT_X1 + 1, RUN_Y1 + 1);
    assert(robot::runs == 0); // Bench selection does not arm Brain RUN.

    selectCell(9);
    assert(selectedAutonIndex() == 24);
    touchSelect(ACT_X1 + 1, RUN_Y1 + 1);
    pros::now += RUN_HOLD_MS;
    holdSelect(true, ACT_X1 + 1, RUN_Y1 + 1);
    assert(robot::runs == 1);
    robot::running = true;
    selectCell(10);
    assert(selectedAutonIndex() == 24);
    touchSelect(ACT_X1 + 1, RUN_Y1 + 1);
    assert(robot::stops == 1);

    robot::running = false;
    COMP_LOCK_AUTON = true;
    selectCell(10);
    assert(autonIndex == 24 && selectedAutonIndex() == 24);
}
