#pragma once

/**
 * @file screen_ui.hpp
 *
 * Brain-screen UI, three tabs:
 *   SELECT  — pick the auton + alliance color by touch (no more editing code
 *             in the queue line). Locks once the match starts.
 *   HEALTH  — pre-match diagnostics: IMU, both pods, all 4 distance sensors,
 *             battery. Everything green = safe to queue.
 *   COMPARE — the pods-vs-distance-sensor odometry tool. Live field map with
 *             both pose estimates + trails, divergence stats (now/max/RMS),
 *             per-sensor accept/reject status, and SYNC / RST / SNAP buttons.
 *
 * Controller interface (runs alongside the tabs):
 *   LEFT/RIGHT cycle the auton, UP toggles alliance color, holding DOWN for
 *   ~0.6s runs the selected routine (blocked whenever field control is
 *   connected). The controller LCD rotates: selection / live divergence /
 *   last Drive Diag summary. Opcontrol hotkeys: X = snapshot, Y = reset
 *   stats, B = sync distance odom to pods.
 */

namespace ui {

enum Tab { TAB_SELECT = 0, TAB_HEALTH, TAB_MOTORS, TAB_COMPARE };

/** Result of the "Drive Diag" auton — shown on the MOTORS tab. */
struct DriveDiagResult {
        bool valid = false;
        float velLeft[3] = {0, 0, 0}; // rpm during the straight push (F, M, B)
        float velRight[3] = {0, 0, 0};
        float curLeft[3] = {0, 0, 0}; // mA during the push
        float curRight[3] = {0, 0, 0};
        float avgVelLeft = 0, avgVelRight = 0; // 11W motors only (5.5W scale oddly)
        float headingDriftDegPerSec = 0; // + = veers right (CW), - = veers left
};

void publishDriveDiag(const DriveDiagResult& result);

/** Start the UI task (call once from initialize, after devices exist). */
void start();

/** Force a tab (e.g. COMPARE when autonomous starts). */
void setTab(Tab tab);

/** Index into AUTON_LIST chosen on the SELECT tab. */
int selectedAutonIndex();

/** Alliance color chosen on the SELECT tab (defaults to red). */
bool isRedAlliance();

/** Freeze the current compare numbers into the snapshot row (also on touch). */
void takeSnapshot();

/** True while a routine started from the SELECT tab's RUN button is running.
 * opcontrol must not command the drivetrain while this is set. */
bool testAutonActive();

/** Persist a tuner verdict (e.g. "P 1.38 D 4.0"): shown on the SELECT tab and
 * in the controller LCD rotation until reboot, so results survive a dead
 * USB listener. */
void publishTuneResult(const char* text);

} // namespace ui
