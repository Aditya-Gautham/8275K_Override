#pragma once

/**
 * @file mode.hpp
 *
 * Competition mode as the rest of the code sees it. A test run started from
 * the SELECT tab (no field, no competition switch) counts as autonomous for
 * every gate that used to read pros::competition directly, so routes, the
 * motion runner and the cascade behave exactly as they do under field
 * control. Under a real field these are plain pass-throughs.
 */
namespace robot {
bool autonomousEnabled(); // field autonomous + enabled, or a SELECT-tab test run
bool fieldAutonomousEnabled(); // real enabled autonomous only (not driver Skills or SELECT RUN)
bool driverEnabled(); // field driver + enabled, and no test run in progress
bool testAutonActive();
/** Run the selected routine without a field: refused while a field is
 * connected or a run is already active. Returns true if a run started. */
bool startTestAuton();
/** Cancel a test run: every gate sees autonomous end within one tick. */
void stopTestAuton();
/** Driver skills: run DRIVER_SKILLS_AUTON inside driver control (field allowed).
 * Refused if "" is configured, a field autonomous period already ran this power
 * cycle, or a run is active. Returns true if a run started. */
bool startDriverSkillsAuton();
} // namespace robot
