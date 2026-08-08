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
 * Controller shortcuts (wired in opcontrol): X = snapshot, Y = reset stats,
 * B = sync distance odom to pods.
 */

namespace ui {

enum Tab { TAB_SELECT = 0, TAB_HEALTH, TAB_COMPARE };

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

} // namespace ui
