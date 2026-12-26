#pragma once

/**
 * @file mode.hpp
 *
 * Competition mode as the rest of the code sees it. A test run started from
 * the SELECT tab (no field or competition switch), or the explicitly enabled
 * Driver Skills opener during the driver period, counts as autonomous for
 * the motion runner and mechanisms.
 */
namespace robot {
bool autonomousEnabled(); // enabled field autonomous or a permitted local route
bool fieldAutonomousEnabled(); // real enabled autonomous only (not driver Skills or SELECT RUN)
bool driverEnabled(); // field driver + enabled, and no test run in progress
bool testAutonActive(); // Includes the local route's cancellation/cleanup.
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
