#pragma once
#include <cstdint>
#include "robot/drive_motor_bench.hpp"
#include "robot/setup_alignment.hpp"
#include "robot/pod_spin.hpp"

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
 *   MOTORS  — live per-motor data and results from drive diagnostics.
 *   TOGGLE  — read-only optical hue wheel and toggle status.
 *   RESULTS — read-only labeled motion outcomes; opens automatically for tests.
 *   RANGE   — distance-sensor mount check: raw reading, the distance from the
 *             tracking center to the wall that the mount offsets imply, and
 *             (when odometry is up) the wall observation vs the current pose.
 *   ALIGN   — R5 setup target checks, automatically opened in driver while
 *             DRIVER_SETUP_ALIGNMENT is true. Joysticks and screen RUN/ZERO
 *             are disabled in that mode; existing mechanism buttons remain live.
 *
 * Controller LCD: live route-frame pose in autonomous, held at the end of
 * the run. Driver telemetry shows startup-relative pose in calibration mode,
 * cascade height (L), and unwrapped cascade shaft angle (A).
 */

namespace wallloc { struct ResetReport; }

namespace ui {

enum Tab { TAB_SELECT = 0, TAB_PREMATCH, TAB_MOTORS, TAB_CASCADE, TAB_RESULTS, TAB_RANGE, TAB_ALIGN, TAB_TOGGLE };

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
void publishMotorBench(const drive_motor_bench::Report& report);

/** Start the UI task (call once from initialize, after devices exist). */
void start();

/** Force a tab (e.g. RESULTS when a test run starts). */
void setTab(Tab tab);

// Replace the previous endpoint at route start. Freeze the current tracked
// pose once after the run, including when field disable interrupts it.
// Retain it across idle bench mode until the driver takes over or a new run starts.
void beginAutonPoseReport();
void freezeAutonPose();
/** Pod Offset Spin result, shown at the bottom of the RESULTS tab until the next spin. */
void reportPodSpin(const pod_spin::Result& result);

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



} // namespace ui
