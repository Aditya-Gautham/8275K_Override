// Archived R4 recorder. Excluded from the default aligner firmware build.
#include "api.h"
#include "pros/error.h"
#include "lemlib/chassis/odom.hpp"
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/chassis/trackingWheel.hpp"
#include "robot/config.hpp"
#include "recorder.hpp"
#include <array>
#include <cmath>
#include <cstdio>
#include <memory>

namespace {
using namespace setup_recorder;
// Sensor objects only: no motors, motor groups, solenoids or competition app.
pros::Imu imu(cfg::IMU_PORT);
pros::Rotation verticalEncoder(cfg::VERTICAL_POD_PORT), horizontalEncoder(cfg::HORIZONTAL_POD_PORT);
lemlib::TrackingWheel vertical(&verticalEncoder, cfg::POD_WHEEL_DIAMETER, cfg::VERTICAL_POD_OFFSET);
lemlib::TrackingWheel horizontal(&horizontalEncoder, cfg::POD_WHEEL_DIAMETER, cfg::HORIZONTAL_POD_OFFSET);
std::array<std::unique_ptr<pros::Distance>, cfg::DS_COUNT> ranges;
constexpr int rangePort(int sensor) {
    return sensor == cfg::DS_BACK ? backDistancePort : cfg::DISTANCE_SENSORS[sensor].port;
}
Capture capture;
bool odomPrimed = false, csvPrinted = false;
double imuStartRaw = unknown;
constexpr uint32_t background = 0x101820, foreground = 0xFFFFFF, accent = 0x2578B8, warning = 0xFFBA40;
constexpr int buttonX1 = 4, buttonY1 = 40, buttonX2 = 475, buttonY2 = 235;

bool readingsUsable() {
    const double raw = imu.get_rotation();
    // Reject SDK error numbers, not angle thresholds or device-status flags.
    return std::isfinite(raw) && raw != double(PROS_ERR) &&
           verticalEncoder.get_position() != PROS_ERR && horizontalEncoder.get_position() != PROS_ERR;
}
bool touchInside() {
    const auto t = pros::screen::touch_status();
    return t.touch_status == pros::E_TOUCH_PRESSED || t.touch_status == pros::E_TOUCH_HELD;
}
Snapshot readSnapshot() {
    Snapshot s;
    s.timestampMs = pros::millis();
    s.poseValid = odomPrimed && readingsUsable();
    const auto p = lemlib::getPose();
    s.x = p.x; s.y = p.y; s.heading = p.theta;
    const auto raw = imu.get_rotation();
    if (std::isfinite(raw) && raw != double(PROS_ERR)) s.imuRaw = raw;
    s.imuStartRaw = imuStartRaw;
    const auto v = verticalEncoder.get_position(), h = horizontalEncoder.get_position();
    if (v != PROS_ERR) s.verticalDegrees = v / 100.0;
    if (h != PROS_ERR) s.horizontalDegrees = h / 100.0;
    for (int i = 0; i < cfg::DS_COUNT; ++i) {
        auto& r = s.ranges[i];
        r.connected = ranges[i] && ranges[i]->is_installed();
        if (r.connected) {
            r.mm = ranges[i]->get_distance();
            r.valid = r.mm > 0 && r.mm != PROS_ERR;
        }
    }
    return s;
}
void draw(const Snapshot& s) {
    pros::screen::set_pen(background); pros::screen::fill_rect(0, 0, 479, 239);
    pros::screen::set_pen(foreground);
    pros::screen::print(pros::E_TEXT_MEDIUM, 12, 5, "8275K AUTON SETUP - RECORDER R4");
    if (!capture.captured()) {
        pros::screen::set_pen(accent); pros::screen::fill_rect(buttonX1, buttonY1, buttonX2, buttonY2);
        pros::screen::set_pen(foreground);
        pros::screen::print(pros::E_TEXT_LARGE, 105, 100, "RECORD NOW");
        pros::screen::print(pros::E_TEXT_SMALL, 45, 150, "Roll to target, stop, tap anywhere to record");
        return;
    }
    pros::screen::set_pen(warning);
    pros::screen::print(pros::E_TEXT_SMALL, 12, 32, "RECORDED - frozen; restart to record again");
    pros::screen::set_pen(foreground);
    pros::screen::print(pros::E_TEXT_SMALL, 12, 52, "Reference: X %.2f in  Y %.2f in  H %.0f deg",
                        referenceX, referenceY, referenceHeading);
    pros::screen::print(pros::E_TEXT_MEDIUM, 12, 72, "X %+.2f   Y %+.2f   H %+.2f", s.x, s.y, s.heading);
    pros::screen::print(pros::E_TEXT_SMALL, 12, 98, "dX %+.2f  dY %+.2f in  dH %+.2f deg",
                        s.dx(), s.dy(), s.dHeading());
    pros::screen::print(pros::E_TEXT_SMALL, 12, 116, "IMU raw %+.2f deg   raw change %+.2f deg",
                        s.imuRaw, s.imuRaw - s.imuStartRaw);
    const char* names[] {"FRONT", "BACK", "LEFT", "RIGHT"};
    for (int i = 0; i < 4; ++i) {
        const auto& r = s.ranges[i];
        const int x = i % 2 == 0 ? 12 : 248, y = 136 + (i / 2) * 16;
        pros::screen::print(pros::E_TEXT_SMALL, x, y, "%s P%d: %d mm", names[i], rangePort(i), r.mm);
    }
    pros::screen::print(pros::E_TEXT_SMALL, 12, 193, "Snapshot in RAM - copy before stopping program");
}
void printCsv(const Snapshot& s) {
    std::printf("record_type,timestamp_ms,ref_x_in,ref_y_in,ref_heading_deg,x_in,y_in,heading_deg,dx_in,dy_in,dheading_deg,pose_valid,imu_raw_deg,imu_delta_raw_deg,vertical_deg,horizontal_deg,front_mm,front_valid,front_connected,back_mm,back_valid,back_connected,left_mm,left_valid,left_connected,right_mm,right_valid,right_connected,imu_scale,pod_diameter_in,vertical_offset_in,horizontal_offset_in,back_port\n");
    std::printf("SETUP_RECORD,%lu,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%d,%.5f,%.5f,%.5f,%.5f",
                static_cast<unsigned long>(s.timestampMs), referenceX, referenceY, referenceHeading,
                s.x, s.y, s.heading, s.dx(), s.dy(), s.dHeading(),
                s.poseValid, s.imuRaw, s.imuRaw - s.imuStartRaw, s.verticalDegrees, s.horizontalDegrees);
    for (const auto& r : s.ranges) {
        if (r.connected && r.mm != PROS_ERR) std::printf(",%d", r.mm);
        else std::printf(",");
        std::printf(",%d,%d", r.valid, r.connected);
    }
    std::printf(",%.8f,%.5f,%.5f,%.5f,%d\n", double(cfg::IMU_SCALE), double(cfg::POD_WHEEL_DIAMETER),
                double(cfg::VERTICAL_POD_OFFSET), double(cfg::HORIZONTAL_POD_OFFSET), backDistancePort);
    std::fflush(stdout);
}
void recorderTask(void*) {
    uint32_t wake = pros::millis(), lastDraw = 0;
    while (true) {
        if (!capture.captured()) {
            if (readingsUsable()) {
                if (!odomPrimed) {
                    lemlib::update(); // Prime existing readings, not a calibration/reset requirement.
                    lemlib::setPose(lemlib::Pose(referenceX, referenceY, referenceHeading));
                    imuStartRaw = imu.get_rotation();
                    odomPrimed = true;
                } else lemlib::update();
            }
            const auto live = readSnapshot();
            if (touchInside()) capture.record(live);
            if (capture.captured() && !csvPrinted) {
                draw(capture.saved()); printCsv(capture.saved()); csvPrinted = true;
            }
            if (uint32_t(pros::millis() - lastDraw) >= 100) {
                draw(capture.captured() ? capture.saved() : live); lastDraw = pros::millis();
            }
        }
        pros::Task::delay_until(&wake, 10);
    }
}
} // namespace

extern "C" void initialize() {
    // Use the existing IMU reading; no reset, retry loop or readiness threshold.
    lemlib::setSensors(lemlib::OdomSensors(&vertical, nullptr, &horizontal, nullptr, &imu,
                                        nullptr, nullptr, nullptr, nullptr),
                      lemlib::Drivetrain(nullptr, nullptr, cfg::TRACK_WIDTH, cfg::DRIVE_WHEEL_DIAMETER,
                                        cfg::DRIVE_WHEEL_RPM, cfg::HORIZONTAL_DRIFT));
    lemlib::setPose(lemlib::Pose(referenceX, referenceY, referenceHeading));
    for (int i = 0; i < cfg::DS_COUNT; ++i)
        if (rangePort(i) > 0) ranges[i] = std::make_unique<pros::Distance>(rangePort(i));
    draw(readSnapshot());
    static pros::Task task(recorderTask, nullptr, "setup-recorder");
}
// All modes remain sensor-only. The persistent recorder works while disabled.
extern "C" void disabled() {}
extern "C" void competition_initialize() {}
extern "C" void autonomous() {}
extern "C" void opcontrol() {}
