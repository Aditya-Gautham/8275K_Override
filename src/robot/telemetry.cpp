#include "robot/telemetry.hpp"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <vector>

#include "main.h"
#include "subsystems/cascade.hpp"

/**
 * Performance design: serial writes can block (slow wireless link, full
 * buffer), so ONLY the low-priority telemetry task ever writes. begin/step/
 * end/target just copy a few bytes under a mutex that is never held across a
 * write — the auton and motion tasks can't be stalled by the laptop link.
 * Cost while running: one snprintf + a few cached device reads per row.
 */

namespace tlm {
namespace {

pros::Mutex lock; // guards everything below; held only for quick copies
bool active = false;
std::uint32_t startMs = 0;

char pending[768]; // header / step / summary lines waiting for the task
int pendingLen = 0;

float targetX = NAN, targetY = NAN, targetTheta = NAN;

// run stats for the summary
lemlib::Pose lastPose(0, 0, 0);
float distance = 0; // in, path length driven
float topSpeed = 0; // in/s
double hottest = 0; // C, hottest drive motor seen
double battStart = 0; // %

float secondsIn() { return (pros::millis() - startMs) / 1000.0f; }

/** append a line to the pending buffer (lock must be held) */
void queue(const char* fmt, ...) {
    va_list args;
    va_start(args, fmt);
    const int room = int(sizeof(pending)) - pendingLen;
    const int n = vsnprintf(pending + pendingLen, room, fmt, args);
    va_end(args);
    if (n > 0) pendingLen += n < room ? n : room - 1;
}

double hottestDriveMotor() {
    double hot = 0;
    for (pros::MotorGroup* side : {&leftMotors, &rightMotors})
        for (double t : side->get_temperature_all())
            if (std::isfinite(t) && t > hot) hot = t;
    return hot;
}

float volts(pros::MotorGroup& side) {
    const std::int32_t mv = side.get_voltage();
    return mv == PROS_ERR ? 0 : mv / 1000.0f;
}

/** one target column: the number, or a dash when the motion doesn't set it */
int targetCell(char* out, int room, float value) {
    return std::isnan(value) ? snprintf(out, room, "%7s", "-") : snprintf(out, room, "%7.1f", value);
}

int formatRow(char* out, int room) {
    const lemlib::Pose pose = chassis.getPose();
    const float moved = pose.distance(lastPose);
    const float speed = moved / (ROW_PERIOD_MS / 1000.0f);
    const double temp = hottestDriveMotor();
    lastPose = pose;
    distance += moved;
    if (speed > topSpeed) topSpeed = speed;
    if (temp > hottest) hottest = temp;

    int n = snprintf(out, room, "%6.2f |%7.1f%7.1f%7.1f |", secondsIn(), pose.x, pose.y, pose.theta);
    n += targetCell(out + n, room - n, targetX);
    n += targetCell(out + n, room - n, targetY);
    n += targetCell(out + n, room - n, targetTheta);
    n += snprintf(out + n, room - n, " |%6.1f%6.1f%6.1f%5.0f%5.0f%7.0f\n", speed, volts(leftMotors),
                  volts(rightMotors), pros::battery::get_capacity(), temp,
                  cascade_bringup::status().encoder.externalDegrees);
    return n;
}

void writerTask() {
    static char out[sizeof(pending) + 128];
    std::uint32_t now = pros::millis();
    while (true) {
        lock.take();
        int n = pendingLen;
        std::copy(pending, pending + pendingLen, out);
        pendingLen = 0;
        if (active) n += formatRow(out + n, int(sizeof(out)) - n);
        lock.give();

        if (n > 0) { // the only (possibly slow) serial write
            fwrite(out, 1, n, stdout);
            fflush(stdout);
        }
        pros::Task::delay_until(&now, ROW_PERIOD_MS);
    }
}

} // namespace

void begin(const char* routineName) {
    // below default priority: never preempts odometry, motions, or the auton
    static pros::Task* task = nullptr;
    if (task == nullptr)
        task = new pros::Task(writerTask, TASK_PRIORITY_DEFAULT - 1, TASK_STACK_DEPTH_DEFAULT, "telemetry");

    lock.take();
    startMs = pros::millis();
    lastPose = chassis.getPose();
    distance = 0;
    topSpeed = 0;
    hottest = 0;
    battStart = pros::battery::get_capacity();
    targetX = targetY = targetTheta = NAN;
    queue("\n================ RUN: %s ================\n", routineName);
    queue("       |        robot        |        target       |\n");
    queue("  t(s) |    x      y   head  |    x      y   head  |  in/s  L(V)  R(V) bat%% temp P10deg\n");
    active = true;
    lock.give();
}

void step(const char* label) {
    lock.take();
    if (active) queue("------ %.2fs  %s\n", secondsIn(), label);
    lock.give();
}

void target(float x, float y, float thetaDeg) {
    lock.take();
    targetX = x;
    targetY = y;
    targetTheta = thetaDeg;
    lock.give();
}

void end() {
    lock.take();
    if (active) {
        active = false;
        const lemlib::Pose pose = chassis.getPose();
        queue("================ END  %.2fs ================\n", secondsIn());
        queue("  final pose   x %.2f  y %.2f  heading %.1f\n", pose.x, pose.y, pose.theta);
        if (!std::isnan(targetX) && !std::isnan(targetY))
            queue("  off target   %.2f in (last target %.1f, %.1f)\n",
                  std::hypot(pose.x - targetX, pose.y - targetY), targetX, targetY);
        if (!std::isnan(targetTheta)) {
            // wrap to [-180, 180): + = turned past the target (over), - = short (under)
            float err = std::fmod(pose.theta - targetTheta + 540.0f, 360.0f) - 180.0f;
            queue("  heading      %+.1f deg vs target %.1f  (%s)\n", err, targetTheta,
                  std::fabs(err) < 0.5f ? "on" : (err > 0 ? "OVER" : "UNDER"));
        }
        queue("  drove        %.1f in, top speed %.1f in/s\n", distance, topSpeed);
        queue("  battery      %.0f%% -> %.0f%%, hottest drive motor %.0f C\n\n", battStart,
              pros::battery::get_capacity(), hottest);
    }
    lock.give();
}

} // namespace tlm
