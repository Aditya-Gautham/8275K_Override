#pragma once

/**
 * @file screen_ui.hpp
 *
 * Brain-screen UI, team tabs plus a read-only CASCADE diagnostics tab:
 *   SELECT  — pick the auton + alliance color by touch (no more editing code
 *             in the queue line). Locks once the match starts.
 *   PREMATCH — one-glance go/no-go before queuing: selected auton + alliance,
 *             IMU, pods, 4 distance sensors | battery, drive + mechanism
 *             motors (plugged in, temps), controller. Red = NO-GO, yellow =
 *             look at it, all green = GO.
 *   MOTORS  — live per-motor data + the last Drive Diag result.
 *   COMPARE — the pods-vs-distance-sensor odometry tool. Live field map with
 *             both pose estimates + trails, divergence stats (now/max/RMS),
 *             per-sensor accept/reject status, and SYNC / RST / SNAP buttons.
 *
 * Controller LCD shows height, startup-zeroed continuous degrees and reference health.
 * No controller selector/run shortcuts are active. Only L1/L2 control the cascade;
 * B toggles H; Y returns the cascade to 6 inches with H open.
 * A/X/d-pad remain inactive. Touch RUN requires validated
 * navigation; default autonomous is None. Cascade has no touch actuators.
 */

namespace ui {

enum Tab { TAB_SELECT = 0, TAB_PREMATCH, TAB_MOTORS, TAB_COMPARE, TAB_CASCADE };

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

} // namespace ui
