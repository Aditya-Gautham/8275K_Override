#pragma once

/**
 * @file telemetry.hpp
 *
 * Run logger: prints a live table of the robot's state to the laptop while a
 * routine runs. View it with `pros terminal` (USB to the brain, or wireless
 * through the controller).
 *
 * Every routine in AUTON_LIST is logged automatically (see runRoutine in
 * autons.cpp) — match autons, skills, and SELECT-tab RUN tests alike.
 * Inside a routine, call tlm::step("name") to mark where you are:
 *
 *     tlm::step("grab pin 1");
 *     chassis.moveToPoint(...);
 *
 * Output: a header, one row every ROW_PERIOD_MS (robot pose, the current
 * motion's target, speed, drive volts, battery, temp), a marker line per step,
 * and an end-of-run summary. Uses only stdio — no extra libraries.
 *
 * Safe to leave on: all serial writing happens on a low-priority background
 * task, so a slow laptop link can never stall the auton or the motion loops.
 */

#include <cmath>

namespace tlm {

// 100 ms keeps the wireless controller link comfortable; over USB 20 is fine.
inline constexpr int ROW_PERIOD_MS = 100;

/** start logging a run (prints the header) */
void begin(const char* routineName);

/** mark the start of a named step inside the run */
void step(const char* label);

/** the pose the current motion is driving toward; NAN = not part of this
 * motion (shown as "-"). The LemLib motions call this themselves. */
void target(float x, float y, float thetaDeg);

/** stop logging (prints the summary) */
void end();

} // namespace tlm
