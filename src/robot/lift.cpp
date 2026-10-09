#include "robot/lift.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>

#include "main.h"
#include "robot/telemetry.hpp"

namespace lift {
namespace {

std::atomic<bool> autoControl {false}; // true = the task below owns the motor
std::atomic<float> targetDeg {0};

float errorDeg() { return targetDeg - position(); }

bool isThere() { return sensorOk() && std::fabs(errorDeg()) <= cfg::LIFT_TOLERANCE_DEG; }

void controlTask() {
    while (true) {
        if (autoControl) {
            const float error = errorDeg();
            // no sensor = no idea where the lift is: stop rather than drive blind
            if (!sensorOk() || std::fabs(error) <= cfg::LIFT_TOLERANCE_DEG) {
                cascade.move(0); // HOLD brake mode keeps it there
            } else {
                const float minSpeed = error > 0 ? cfg::LIFT_MIN_SPEED_UP : cfg::LIFT_MIN_SPEED_DOWN;
                const float power = std::clamp(std::fabs(cfg::LIFT_KP * error), minSpeed, cfg::LIFT_MAX_SPEED);
                cascade.move(int(std::copysign(power, error)));
            }
        }
        pros::delay(10);
    }
}

} // namespace

void start() {
    liftRotation.reset_position();
    static pros::Task* task = nullptr;
    if (task == nullptr) task = new pros::Task(controlTask, "lift");
}

void goTo(cfg::LiftHeight height) {
    targetDeg = cfg::LIFT_HEIGHT_DEG[int(height)];
    autoControl = true;
}

bool waitUntilThere(int timeoutMs) {
    const std::uint32_t start = pros::millis();
    while (!isThere()) {
        // the lift will never move without its sensor — don't burn the timeout
        if (!sensorOk()) {
            tlm::step("LIFT ROTATION SENSOR NOT DETECTED - check cfg::LIFT_ROTATION_PORT");
            return false;
        }
        if (int(pros::millis() - start) >= timeoutMs) {
            char note[48];
            snprintf(note, sizeof(note), "LIFT TIMEOUT  %.0f deg short", errorDeg());
            tlm::step(note);
            return false;
        }
        pros::delay(10);
    }
    return true;
}

bool goToAndWait(cfg::LiftHeight height, int timeoutMs) {
    goTo(height);
    return waitUntilThere(timeoutMs);
}

void release() { autoControl = false; }

bool sensorOk() { return liftRotation.is_installed(); }

float position() {
    const std::int32_t centideg = liftRotation.get_position();
    return centideg == PROS_ERR ? 0 : centideg / 100.0f;
}

} // namespace lift
