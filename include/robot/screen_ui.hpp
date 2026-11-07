#pragma once
#include <cstdint>
#include "robot/setup_alignment.hpp"

/**
 * @file screen_ui.hpp
 *
 * Brain-screen UI, team tabs plus a read-only CASCADE diagnostics tab:
 *   SELECT  — pick the auton + alliance color by touch (no more editing code
 *             in the queue line). Locks once the match starts. ZERO seeds the
 *             pose from the setup jig (cfg::SETUP_*) and shows the live
 *             tracked X / Y / heading while the robot is pushed into place.
 *             RUN (hold 1 s, only without a field) runs the selected routine
 *             exactly as the field would; STOP cancels it.
 *   PREMATCH — one-glance go/no-go before queuing: selected auton + alliance,
 *             IMU, pods, 4 distance sensors | battery, drive + mechanism
 *             motors (plugged in, temps), controller. Red = NO-GO, yellow =
 *             look at it, all green = GO.
 *   MOTORS  — live per-motor data + the last Drive Diag result.
 *   COMPARE — the pods-vs-distance-sensor odometry tool. Live field map with
 *             both pose estimates + trails, divergence stats (now/max/RMS),
 *             per-sensor accept/reject status, and SYNC / RST / SNAP buttons.
 *   RESULTS — read-only labeled motion outcomes; opens automatically for tests.
 *   RANGE   — distance-sensor mount check: raw reading, the distance from the
 *             tracking center to the wall that the mount offsets imply, and
 *             (when odometry is up) the wall observation vs the current pose.
 *   ALIGN   — R5 setup target checks, automatically opened in driver while
 *             DRIVER_SETUP_ALIGNMENT is true. Joysticks and screen RUN/ZERO
 *             are disabled in that mode; existing mechanism buttons remain live.
 *
 * Controller LCD shows cascade height, continuous degrees and raw odometry X/Y/heading.
 * No controller selector/run shortcuts are active. Only L1/L2 control the cascade;
 * B toggles H independently; R1 starts the cascade return and may open H once
 * at request time when there is no simultaneous fresh B press.
 * R2 toggles the paired pneumatic toggles on G (UP/retracted or DOWN/vented).
 * A/X/Y/d-pad remain inactive. Routes dispatch from autonomous(), which the
 * field calls or the SELECT-tab RUN calls when no field is connected (see
 * robot/mode.hpp); default is Elims Opener.
 */

namespace wallloc { struct ResetReport; }

namespace ui {

enum Tab { TAB_SELECT = 0, TAB_PREMATCH, TAB_MOTORS, TAB_COMPARE, TAB_CASCADE, TAB_RESULTS, TAB_RANGE, TAB_ALIGN };

// Read-only snapshot from the driver tick; rendering never resets pose or commands motors.
void updateAlignment(const setup_recorder::AlignmentState& state, bool referenceValid, bool referenceLost);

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

// Retain a final odometry snapshot on all three controller rows until driver
// control starts or the next Elims run clears it. Heading degrees, X/Y inches.
void reportAutonPose(float x, float y, float heading);
void clearAutonPoseReport();

// Brain-only reset history, published without blocking the autonomous worker.
// Coordinates are route-frame inches; deltas are the changes actually applied.
void beginDistanceResetRun(uint32_t run);
void reportDistanceReset(const wallloc::ResetReport& report,
                         float beforeX, float beforeY, float afterX, float afterY,
                         bool acceptX, bool acceptY, bool rejectX, bool rejectY);

/** Index into AUTON_LIST chosen on the SELECT tab. */
int selectedAutonIndex();

/** True after ZERO on the SELECT tab until a routine consumes it: routes keep
 * the tracked (pushed-in) pose instead of seeding their own start pose. */
bool setupPoseArmed();
void clearSetupPose();

/** Alliance color chosen on the SELECT tab (defaults to red). */
bool isRedAlliance();

/** Freeze the current compare numbers into the snapshot row (also on touch). */
void takeSnapshot();


} // namespace ui
