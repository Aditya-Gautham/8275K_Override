#include <cassert>
#include <cstdint>
#include <string_view>
#include <utility>
#include <vector>
#include "robot/competition.hpp"
#include "robot/mode.hpp"

namespace fixture {
bool field = true, disabled = false, auton = false;
bool a = false, x = false, disableBeforeRoute = false;
uint32_t ms = 0;
void (*pending)(void*) = nullptr;
enum Event { FourPin, MatchAuton, PrepareDriver, Drive };
std::vector<Event> events;
struct DriverTickDone {};
}

constexpr int TASK_PRIORITY_DEFAULT = 0, TASK_STACK_DEPTH_DEFAULT = 0;
namespace pros {
namespace competition {
bool is_connected() { return fixture::field; }
bool is_disabled() { return fixture::disabled; }
bool is_autonomous() { return fixture::auton; }
}
namespace c {
void* task_create(void (*run)(void*), void*, int, int, const char*) {
    assert(!fixture::pending);
    fixture::pending = run;
    return &fixture::pending;
}
}
uint32_t millis() { return fixture::ms; }
void delay(unsigned ms) {
    fixture::ms += ms;
    if (auto run = std::exchange(fixture::pending, nullptr)) {
        if (fixture::disableBeforeRoute) fixture::disabled = true;
        run(nullptr);
    }
}
struct Task {
    static void delay_until(uint32_t*, unsigned) { throw fixture::DriverTickDone{}; }
};
enum Digital {
    E_CONTROLLER_DIGITAL_A, E_CONTROLLER_DIGITAL_X, E_CONTROLLER_DIGITAL_R1, E_CONTROLLER_DIGITAL_R2,
    E_CONTROLLER_DIGITAL_B, E_CONTROLLER_DIGITAL_L1, E_CONTROLLER_DIGITAL_L2
};
enum Analog { E_CONTROLLER_ANALOG_LEFT_Y, E_CONTROLLER_ANALOG_RIGHT_X };
constexpr int E_MOTOR_BRAKE_COAST = 0;
}

namespace cfg { constexpr bool SCREEN_RUN_ENABLED = true; }
namespace motion_config { constexpr unsigned handoffMs = 250; }
namespace drive_bringup { constexpr unsigned updateMs = 10; }
namespace ui {
enum { TAB_ALIGN };
void setTab(int) {}
void beginAutonPoseReport() {}
void freezeAutonPose() {}
int selectedAutonIndex() { return 2; }
}
namespace driver_controls {
struct HomeButton { bool update(bool, int) { return false; } };
std::pair<int, int> drive(int throttle, int steer) { return {throttle, steer}; }
int lift(bool, int, int) { return 0; }
}
namespace motiontest {
bool prepareDriver() {
    assert(!robot::testAutonActive());
    fixture::events.push_back(fixture::PrepareDriver);
    return true;
}
void driverArcade(int, int) {
    assert(robot::driverEnabled());
    fixture::events.push_back(fixture::Drive);
}
}
struct {
    int is_connected() const { return 2; }
    int get_digital(pros::Digital button) const {
        return button == pros::E_CONTROLLER_DIGITAL_A ? fixture::a :
               button == pros::E_CONTROLLER_DIGITAL_X ? fixture::x : false;
    }
    int get_analog(pros::Analog) const { return 20; }
} controller;
struct {
    void cancelAllMotions() {}
    void setBrakeMode(int) {}
} chassis;
struct {
    struct Claw { void stop() {} } jaw;
    Claw& claw() { return jaw; }
    void beginDriverControl(bool, bool) {}
    int updateDriverClaw(bool, bool, bool) { return 0; }
    void updateDriverLift(int, bool, int) {}
} superstructure;
void driverAlignmentTick(bool = false) {}
void cancelRoutine() {}
void stopAll() {}

struct AutonRoutine { bool fieldOnlyLiftTest = false; };
constexpr AutonRoutine AUTON_LIST[3]{};
constexpr int AUTON_COUNT = 3;
int autonIndexByName(std::string_view name) { return name == "Four Pin" ? 1 : 0; }
void runRoutine(int index) {
    assert(robot::autonomousEnabled() && !robot::driverEnabled());
    if (index == 1) {
        assert(robot::testAutonActive() && !fixture::auton && !fixture::disabled);
        fixture::events.push_back(fixture::FourPin);
    } else {
        assert(index == 2 && robot::fieldAutonomousEnabled());
        fixture::events.push_back(fixture::MatchAuton);
    }
}

namespace {
bool driverEnabled() { return robot::driverEnabled(); }
#include "driver_skills_mode_under_test.inc"
#include "driver_skills_callbacks_under_test.inc"

int main(int argc, char** argv) {
    assert(argc == 2);
    using namespace fixture;
    const std::string_view scenario(argv[1]);
    auto driverTick = [] { try { opcontrol(); } catch (const DriverTickDone&) {} };
    if (scenario == "field") {
        driverTick();
        assert((events == std::vector{FourPin, PrepareDriver, Drive}));
        events.clear();
        driverTick();
        assert((events == std::vector{PrepareDriver, Drive})); // No replay on re-enable.
    } else if (scenario == "match") {
        auton = true;
        autonomous();
        auton = false;
        driverTick();
        assert((events == std::vector{MatchAuton, PrepareDriver, Drive}));
    } else if (scenario == "cancel") {
        a = true;
        driverTick();
        assert((events == std::vector{PrepareDriver, Drive}));
    } else if (scenario == "disable") {
        disableBeforeRoute = true;
        driverTick();
        assert((events == std::vector{PrepareDriver})); // No route or joystick motion.
    } else {
        assert(scenario == "practice");
        field = false;
        driverTick();
        assert((events == std::vector{PrepareDriver, Drive})); // No launch on startup.
        events.clear();
        x = true;
        driverTick();
        assert((events == std::vector{PrepareDriver, FourPin, PrepareDriver, Drive}));
    }
    assert(!robot::testAutonActive());
}
