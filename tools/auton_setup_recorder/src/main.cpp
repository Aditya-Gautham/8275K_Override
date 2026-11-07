#include "api.h"
#include "pros/error.h"
#include "lemlib/chassis/odom.hpp"
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/chassis/trackingWheel.hpp"
#include "robot/config.hpp"
#include "alignment.hpp"
#include "guide.hpp"
#include <atomic>
#include <cmath>

// Slot-8 setup aligner. Flow (see README):
//   1. Put the tracking center on the reference spot (recorder.hpp) facing 180.
//   2. Pick the auton on the screen.
//   3. Press START (or let a timed run / field start autonomous): the pose is
//      seeded to the reference and the screen guides you (push forward/back,
//      slide left/right, turn) until the robot sits on that auton's start pose.
// Sensor-only: no drive, lift or pneumatic commands anywhere in this program.
namespace {
using namespace setup_recorder;
// Sensor objects only. BACK, LEFT and RIGHT are not initialized or consulted.
pros::Imu imu(cfg::IMU_PORT);
pros::Rotation verticalEncoder(cfg::VERTICAL_POD_PORT), horizontalEncoder(cfg::HORIZONTAL_POD_PORT);
lemlib::TrackingWheel vertical(&verticalEncoder, cfg::POD_WHEEL_DIAMETER, cfg::VERTICAL_POD_OFFSET);
lemlib::TrackingWheel horizontal(&horizontalEncoder, cfg::POD_WHEEL_DIAMETER, cfg::HORIZONTAL_POD_OFFSET);
pros::Distance front(cfg::DISTANCE_SENSORS[cfg::DS_FRONT].port);
static_assert(cfg::DS_FRONT == 0);
Aligner aligner(alignmentTarget, alignmentTolerance); // rebuilt for the selected auton at START
Session session;
std::atomic<bool> startRequested {false}; // START button, or autonomous() from a timed run / field
bool odomPrimed = false, startBlocked = false;

bool readingsUsable() {
    const double raw = imu.get_rotation();
    return std::isfinite(raw) && raw != double(PROS_ERR) &&
           verticalEncoder.get_position() != PROS_ERR && horizontalEncoder.get_position() != PROS_ERR;
}
Snapshot readSnapshot() {
    Snapshot s;
    s.timestampMs = pros::millis();
    s.poseValid = odomPrimed && session.phase() == Session::Phase::Align && readingsUsable();
    const auto p = lemlib::getPose();
    s.x = p.x; s.y = p.y; s.heading = p.theta;
    const auto read = [](pros::Distance& sensor) {
        Range r;
        r.connected = sensor.is_installed();
        if (r.connected) { r.mm = sensor.get_distance(); r.valid = r.mm >= 20 && r.mm <= 2000; }
        return r;
    };
    s.ranges[0] = read(front);
    return s;
}

// ---- screen layout (480 x 240) --------------------------------------------
constexpr uint32_t white = 0xFFFFFF, dark = 0x101820, panel = 0x2A3340, pick = 0x1F5FBF, red = 0x7A2020,
                   amber = 0x805900, green = 0x17632C, flashGreen = 0x1DB54A, dim = 0x9AA4B2;
constexpr int AUTON_X1 = 8, AUTON_X2 = 300, AUTON_Y0 = 64, AUTON_H = 34, AUTON_GAP = 6;
constexpr int START_X1 = 318, START_X2 = 472, START_Y1 = 64, START_Y2 = 140;
constexpr int BACK_X1 = 372, BACK_X2 = 472, BACK_Y1 = 204, BACK_Y2 = 236; // ALIGN: back to the list

bool inRect(int x, int y, int x1, int y1, int x2, int y2) { return x >= x1 && x <= x2 && y >= y1 && y <= y2; }
void rect(uint32_t color, int x1, int y1, int x2, int y2) { pros::screen::set_pen(color); pros::screen::fill_rect(x1, y1, x2, y2); }
void autonRect(int i, int& y1, int& y2) { y1 = AUTON_Y0 + i * (AUTON_H + AUTON_GAP); y2 = y1 + AUTON_H - 1; }

void drawSelect(bool usable) {
    rect(dark, 0, 0, 479, 239);
    pros::screen::set_pen(white);
    pros::screen::print(pros::E_TEXT_MEDIUM, 8, 4, "8275K AUTON SETUP - ALIGNER R5");
    pros::screen::print(pros::E_TEXT_SMALL, 8, 30, "1. Robot on the reference: (%.2f, %.2f) facing %.0f",
                        referenceX, referenceY, referenceHeading);
    pros::screen::print(pros::E_TEXT_SMALL, 8, 44, "2. Pick the auton   3. START, then push to the target");
    for (int i = 0; i < auton_starts::COUNT; ++i) {
        int y1, y2; autonRect(i, y1, y2);
        const auto& s = auton_starts::LIST[i];
        rect(i == session.selected() ? pick : panel, AUTON_X1, y1, AUTON_X2, y2);
        pros::screen::set_pen(white);
        pros::screen::print(pros::E_TEXT_SMALL, AUTON_X1 + 8, y1 + 10, "%s  (%.2f, %.2f, %.1f)", s.name, s.x, s.y, s.heading);
    }
    rect(usable ? green : amber, START_X1, START_Y1, START_X2, START_Y2);
    pros::screen::set_pen(white);
    pros::screen::print(pros::E_TEXT_MEDIUM, START_X1 + 42, START_Y1 + 28, "START");
    pros::screen::set_pen(startBlocked ? 0xFF8080 : dim);
    pros::screen::print(pros::E_TEXT_SMALL, START_X1, START_Y2 + 8, usable ? "sensors: OK" : "sensors: NO DATA");
    pros::screen::set_pen(dim);
    pros::screen::print(pros::E_TEXT_SMALL, 8, 218, "A timed run / field autonomous also presses START.");
}

void drawAlign(const AlignmentState& state, const Guidance& g, uint32_t now) {
    const bool flash = state.aligned && uint32_t(now - state.alignedAtMs) < 200;
    rect(state.aligned ? (flash ? flashGreen : green) : dark, 0, 0, 479, 239);
    pros::screen::set_pen(white);
    pros::screen::print(pros::E_TEXT_MEDIUM, 8, 4, "8275K AUTON SETUP - ALIGNER R5");
    rect(state.aligned ? green : state.allInRange ? amber : red, 5, 28, 474, 51);
    pros::screen::set_pen(white);
    pros::screen::print(pros::E_TEXT_MEDIUM, 12, 30, "%s", state.aligned ? "ALIGNED" :
                        state.allInRange ? "IN RANGE - HOLD STILL" : "PUSH ROBOT TO TARGET");
    pros::screen::print(pros::E_TEXT_SMALL, 8, 55, "Auton: %s | ref %.2f, %.2f, %.0fdeg", session.start().name,
                        referenceX, referenceY, referenceHeading);
    pros::screen::print(pros::E_TEXT_SMALL, 10, 73, "CHECK");
    pros::screen::print(pros::E_TEXT_SMALL, 145, 73, "CURRENT");
    pros::screen::print(pros::E_TEXT_SMALL, 250, 73, "TARGET");
    pros::screen::print(pros::E_TEXT_SMALL, 359, 73, "ERROR");
    const char* names[] {"X (in)", "Y (in)", "Heading deg", "Front P19 mm"};
    for (int i = 0; i < 4; ++i) {
        const auto& c = state.checks[i];
        const int y = 92 + i * 22;
        const bool ignored = !std::isfinite(c.target);
        rect(ignored ? panel : c.within ? green : red, 5, y - 2, 474, y + 17);
        pros::screen::set_pen(white);
        pros::screen::print(pros::E_TEXT_SMALL, 10, y, "%s", names[i]);
        if (ignored) { pros::screen::print(pros::E_TEXT_SMALL, 145, y, "--   (not used for this auton)"); continue; }
        pros::screen::print(pros::E_TEXT_SMALL, 145, y, "%+.2f", c.current);
        pros::screen::print(pros::E_TEXT_SMALL, 250, y, "%+.2f", c.target);
        pros::screen::print(pros::E_TEXT_SMALL, 359, y, "%+.2f", c.error);
    }
    // "move this way": robot-relative, so it reads the same whichever way the robot faces
    pros::screen::set_pen(white);
    if (g.valid) {
        pros::screen::print(pros::E_TEXT_SMALL, 8, 184, "PUSH %s %.1f in   SLIDE %s %.1f in   TURN %s %.1f deg",
                            g.forwardIn >= 0 ? "FWD " : "BACK", std::fabs(g.forwardIn),
                            g.rightIn >= 0 ? "RIGHT" : "LEFT ", std::fabs(g.rightIn),
                            g.turnCwDeg >= 0 ? "CW " : "CCW", std::fabs(g.turnCwDeg));
    } else {
        pros::screen::print(pros::E_TEXT_SMALL, 8, 184, "sensors: NO DATA - put the robot back on the reference, START again");
    }
    pros::screen::set_pen(dim);
    pros::screen::print(pros::E_TEXT_SMALL, 8, 206, "+/-.5in XY | +/-1deg | stable .5s");
    pros::screen::print(pros::E_TEXT_SMALL, 8, 222, "START again (from the list) re-seeds the reference");
    rect(panel, BACK_X1, BACK_Y1, BACK_X2, BACK_Y2);
    pros::screen::set_pen(white);
    pros::screen::print(pros::E_TEXT_SMALL, BACK_X1 + 14, BACK_Y1 + 10, "RESELECT");
}

void handleTouch(int x, int y) {
    if (session.phase() == Session::Phase::Select) {
        for (int i = 0; i < auton_starts::COUNT; ++i) {
            int y1, y2; autonRect(i, y1, y2);
            if (inRect(x, y, AUTON_X1, y1, AUTON_X2, y2)) { session.select(i); return; }
        }
        if (inRect(x, y, START_X1, START_Y1, START_X2, START_Y2)) startRequested.store(true);
    } else if (inRect(x, y, BACK_X1, BACK_Y1, BACK_X2, BACK_Y2)) {
        session.reselect();
    }
}

void alignerTask(void*) {
    uint32_t wake = pros::millis(), lastDraw = 0;
    bool wasPressed = false;
    while (true) {
        const bool usable = readingsUsable();
        if (usable) {
            if (!odomPrimed) {
                lemlib::update(); // Prime current sensor readings; the pose is seeded at START.
                odomPrimed = true;
            } else lemlib::update();
        }
        const auto touch = pros::screen::touch_status();
        const bool pressed = touch.touch_status == pros::E_TOUCH_PRESSED || touch.touch_status == pros::E_TOUCH_HELD;
        if (pressed && !wasPressed) handleTouch(touch.x, touch.y);
        wasPressed = pressed;
        if (startRequested.exchange(false)) {
            if (usable && odomPrimed) {
                // The robot is sitting on the reference spot: that is the pose from here on.
                lemlib::setPose(lemlib::Pose(referenceX, referenceY, referenceHeading));
                aligner = Aligner(session.begin(), alignmentTolerance);
                startBlocked = false;
            } else startBlocked = true; // no IMU / pod data yet: stay on the list and say so
        }
        const auto s = readSnapshot();
        const auto& state = aligner.update(s);
        if (uint32_t(s.timestampMs - lastDraw) >= 100) {
            if (session.phase() == Session::Phase::Select) drawSelect(usable);
            else drawAlign(state, s.poseValid ? guidance(s.x, s.y, s.heading, targetFor(session.start())) : Guidance{},
                           s.timestampMs);
            lastDraw = s.timestampMs;
        }
        pros::Task::delay_until(&wake, 10);
    }
}
} // namespace

extern "C" void initialize() {
    // Immediate display; no forced calibration, startup wait or motion.
    lemlib::setSensors(lemlib::OdomSensors(&vertical, nullptr, &horizontal, nullptr, &imu,
                                        nullptr, nullptr, nullptr, nullptr),
                      lemlib::Drivetrain(nullptr, nullptr, cfg::TRACK_WIDTH, cfg::DRIVE_WHEEL_DIAMETER,
                                        cfg::DRIVE_WHEEL_RPM, cfg::HORIZONTAL_DRIFT));
    lemlib::setPose(lemlib::Pose(referenceX, referenceY, referenceHeading));
    drawSelect(false);
    static pros::Task task(alignerTask, nullptr, "setup-aligner");
}
extern "C" void disabled() {}
extern "C" void competition_initialize() {}
extern "C" void autonomous() { startRequested.store(true); } // timed run / field start = START
extern "C" void opcontrol() {}
