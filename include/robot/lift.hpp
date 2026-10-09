#pragma once

/**
 * @file lift.hpp
 *
 * Cascade lift height presets for AUTONOMOUS. Driver control still moves the
 * cascade motor directly (L1/L2) and is never touched by this.
 *
 * Height is measured by the cascade ROTATION SENSOR (cfg::LIFT_ROTATION_PORT).
 * Heights and gains live in robot/config.hpp (LiftHeight, LIFT_*).
 *
 *     lift::goTo(cfg::LiftHeight::DROP_SHORT_GOAL);       // start moving, don't wait
 *     chassis.moveToPoint(...);                           // drive while it rises
 *     lift::waitUntilThere(1500);                         // then make sure it arrived
 *
 *     lift::goToAndWait(cfg::LiftHeight::DOWN, 1500);     // both in one call
 */

#include "robot/config.hpp"

namespace lift {

/** Zero the lift and start its control task. Call once from initialize(),
 * with the lift fully down. */
void start();

/** Head for a preset height; returns immediately. */
void goTo(cfg::LiftHeight height);

/** Block until the lift is within tolerance of its target, or timeoutMs runs
 * out. Returns true if it arrived; a timeout is noted in the telemetry log. */
bool waitUntilThere(int timeoutMs);

/** goTo + waitUntilThere. */
bool goToAndWait(cfg::LiftHeight height, int timeoutMs);

/** Give the motor back to driver control (opcontrol calls this). */
void release();

/** False when the rotation sensor is unplugged — the lift then refuses to move. */
bool sensorOk();

/** Current height, rotation-sensor degrees above the bottom. */
float position();

} // namespace lift
