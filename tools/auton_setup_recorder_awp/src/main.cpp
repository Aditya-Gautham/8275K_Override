#include "api.h"
#include "pros/error.h"
#include "lemlib/chassis/odom.hpp"
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/chassis/trackingWheel.hpp"
#include "robot/config.hpp"
#include "alignment.hpp"
// Copy of the slot-8 aligner (tools/auton_setup_recorder) for the AWP-side setup:
// different reference spot and target (include/recorder.hpp, include/alignment.hpp).
#include <cmath>

namespace {
using namespace setup_recorder;
// Sensor objects only. BACK, LEFT and RIGHT are not initialized or consulted.
pros::Imu imu(cfg::IMU_PORT);
pros::Rotation verticalEncoder(cfg::VERTICAL_POD_PORT), horizontalEncoder(cfg::HORIZONTAL_POD_PORT);
lemlib::TrackingWheel vertical(&verticalEncoder, cfg::POD_WHEEL_DIAMETER, cfg::VERTICAL_POD_OFFSET);
lemlib::TrackingWheel horizontal(&horizontalEncoder, cfg::POD_WHEEL_DIAMETER, cfg::HORIZONTAL_POD_OFFSET);
pros::Distance front(cfg::DISTANCE_SENSORS[cfg::DS_FRONT].port);
static_assert(cfg::DS_FRONT == 0);
Aligner aligner(alignmentTarget, alignmentTolerance);
bool odomPrimed = false;

bool readingsUsable() {
    const double raw = imu.get_rotation();
    return std::isfinite(raw) && raw != double(PROS_ERR) &&
           verticalEncoder.get_position() != PROS_ERR && horizontalEncoder.get_position() != PROS_ERR;
}
Snapshot readSnapshot() {
    Snapshot s;
    s.timestampMs = pros::millis();
    s.poseValid = odomPrimed && readingsUsable();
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
void draw(const AlignmentState& state, uint32_t now) {
    constexpr uint32_t white = 0xFFFFFF, dark = 0x101820, red = 0x7A2020, green = 0x17632C;
    const bool flash = state.aligned && uint32_t(now - state.alignedAtMs) < 200;
    pros::screen::set_pen(state.aligned ? (flash ? 0x1DB54A : green) : dark);
    pros::screen::fill_rect(0, 0, 479, 239);
    pros::screen::set_pen(white);
    pros::screen::print(pros::E_TEXT_MEDIUM, 8, 4, "8275K AUTON SETUP - ALIGNER AWP (slot 7)");
    pros::screen::set_pen(state.aligned ? green : state.allInRange ? 0x805900 : red);
    pros::screen::fill_rect(5, 28, 474, 51);
    pros::screen::set_pen(white);
    pros::screen::print(pros::E_TEXT_MEDIUM, 12, 30, "%s", state.aligned ? "ALIGNED" :
                        state.allInRange ? "IN RANGE - HOLD STILL" : "ADJUST TO TARGET");
    pros::screen::print(pros::E_TEXT_SMALL, 8, 55, "Reference: %.2f, %.2f, %.0fdeg | target: Solo AWP start", referenceX, referenceY, referenceHeading);
    pros::screen::print(pros::E_TEXT_SMALL, 10, 73, "CHECK");
    pros::screen::print(pros::E_TEXT_SMALL, 145, 73, "CURRENT");
    pros::screen::print(pros::E_TEXT_SMALL, 250, 73, "TARGET");
    pros::screen::print(pros::E_TEXT_SMALL, 359, 73, "ERROR");
    const char* names[] {"X (in)", "Y (in)", "Heading deg", "Front P19 mm"};
    for (int i = 0; i < 4; ++i) {
        const auto& c = state.checks[i];
        const int y = 92 + i * 24;
        const bool ignored = !std::isfinite(c.target); // front row without a recorded target
        pros::screen::set_pen(ignored ? 0x2A3340 : c.within ? green : red);
        pros::screen::fill_rect(5, y - 2, 474, y + 19);
        pros::screen::set_pen(white);
        pros::screen::print(pros::E_TEXT_SMALL, 10, y, "%s", names[i]);
        if (ignored) { pros::screen::print(pros::E_TEXT_SMALL, 145, y, "--   (no recorded target: not checked)"); continue; }
        pros::screen::print(pros::E_TEXT_SMALL, 145, y, "%+.2f", c.current);
        pros::screen::print(pros::E_TEXT_SMALL, 250, y, "%+.2f", c.target);
        pros::screen::print(pros::E_TEXT_SMALL, 359, y, "%+.2f", c.error);
    }
    pros::screen::set_pen(white);
    pros::screen::print(pros::E_TEXT_SMALL, 8, 218, "+/-.5in XY | +/-1deg | stable .5s");
}
void alignerTask(void*) {
    uint32_t wake = pros::millis(), lastDraw = 0;
    while (true) {
        if (readingsUsable()) {
            if (!odomPrimed) {
                lemlib::update(); // Prime current sensor readings, then seed the supplied reference.
                lemlib::setPose(lemlib::Pose(referenceX, referenceY, referenceHeading));
                odomPrimed = true;
            } else lemlib::update();
        }
        const auto s = readSnapshot();
        const auto& state = aligner.update(s);
        if (uint32_t(s.timestampMs - lastDraw) >= 100) { draw(state, s.timestampMs); lastDraw = s.timestampMs; }
        pros::Task::delay_until(&wake, 10);
    }
}
} // namespace

extern "C" void initialize() {
    // Immediate display; no forced calibration, startup wait, touch action or motion.
    lemlib::setSensors(lemlib::OdomSensors(&vertical, nullptr, &horizontal, nullptr, &imu,
                                        nullptr, nullptr, nullptr, nullptr),
                      lemlib::Drivetrain(nullptr, nullptr, cfg::TRACK_WIDTH, cfg::DRIVE_WHEEL_DIAMETER,
                                        cfg::DRIVE_WHEEL_RPM, cfg::HORIZONTAL_DRIFT));
    lemlib::setPose(lemlib::Pose(referenceX, referenceY, referenceHeading));
    draw(aligner.update(readSnapshot()), pros::millis());
    static pros::Task task(alignerTask, nullptr, "setup-aligner");
}
extern "C" void disabled() {}
extern "C" void competition_initialize() {}
extern "C" void autonomous() {}
extern "C" void opcontrol() {}
