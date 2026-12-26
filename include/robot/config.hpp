#pragma once

/**
 * @file config.hpp
 *
 * Single source of truth for ROBOT HARDWARE configuration.
 * Every port, dimension, and sensor mount lives here — nowhere else.
 *
 * Rebuilt hardware overrides the team baseline. IMU/pod geometry and all range
 * configuration remain unvalidated; manual drive/cascade do not depend on them.
 *
 * Conventions used across the whole codebase:
 *  - Units: inches and degrees.
 *  - Field frame: origin at field center. +X = east (right when viewed from
 *    the red/skills driver station), +Y = north. Walls at +/- field::HALF.
 *  - Heading: LemLib compass convention. 0 = +Y (north), clockwise positive.
 *  - Robot frame (for sensor mounts): origin at the tracking center,
 *    +Y = robot forward, +X = robot right, angles clockwise from forward.
 */

#include <cstdint>
#include <limits>
#include "robot/drive_bringup_config.hpp"

namespace cfg {

// ---------------------------------------------------------------------------
// Drivetrain
// ---------------------------------------------------------------------------
// Negative port = motor reversed (PROS convention). All left motors spin one
// way, all right motors the other, so exactly one side is reversed here.
// FIRST-DRIVE CHECK: push forward on the stick —
//   robot drives backward -> negate BOTH sides' signs
//   robot spins in place  -> negate ONE side's signs
//
// MIDDLE MOTORS (ports 16 and 13) ARE 5.5W — 4x11W + 2x5.5W = the 55W
// drivetrain cap (rule R11). 5.5W motors misreport encoder position inside
// motor groups (LemLib issue #186), so everything that MEASURES distance uses
// the 11W-only TRACKING_MOTOR_PORTS groups below; all 6 still DRIVE.
inline constexpr auto LEFT_MOTOR_PORTS = drive_bringup::leftPorts; // front, middle(5.5W), back
inline constexpr auto RIGHT_MOTOR_PORTS = drive_bringup::rightPorts; // front, middle(5.5W), back

// No wrist/intake is initialized. P3 is the motorized claw; ADI H is the lift switch.
// Cascade P4/P19/P20 is exclusively owned by subsystems/cascade.cpp.

// 11W motors only (front + back of each side) — used for odometry math when the
// pods are off, and by distanceOdom. Never for driving. Must match the
// front/back entries of the *_MOTOR_PORTS arrays above, same signs.
inline constexpr int8_t LEFT_TRACKING_MOTOR_PORTS[] = {-14, -17};
inline constexpr int8_t RIGHT_TRACKING_MOTOR_PORTS[] = {11, 15};

inline constexpr float TRACK_WIDTH = drive_bringup::trackWidthIn; // in, left wheels to right wheels
inline constexpr float DRIVE_WHEEL_DIAMETER = drive_bringup::wheelDiameterIn; // in, lemlib::Omniwheel::OLD_325
inline constexpr float DRIVE_WHEEL_RPM = 450; // wheel rpm (600 rpm blue carts, geared down)
inline constexpr float MOTOR_CARTRIDGE_RPM = 600; // blue cartridges
inline constexpr float HORIZONTAL_DRIFT = 2; // lemlib: 2 = all omnis, 8 = traction

// ---------------------------------------------------------------------------
// Odometry pods + IMU
// ---------------------------------------------------------------------------
inline constexpr int IMU_PORT = drive_bringup::pending::imuPort;

// P9 regression: actual minus raw grows by 0.8704848485 degrees per turn.
// Ten-turn equivalent; the controller already displays the scaled heading.
inline constexpr float IMU_DEG_PER_10_TURNS = 3591.29515f;
inline constexpr float IMU_SCALE = 3600.0f / IMU_DEG_PER_10_TURNS;

// true: LemLib odometry = vertical + horizontal pods + IMU (normal).
// false: pods off the robot — falls back to the 11W tracking motor groups + IMU
// (no horizontal wheel -> sideways drift is invisible, expect lower accuracy).
inline constexpr bool PODS_INSTALLED = true;

// Negative port = rotation sensor reversed.
// POD DIRECTION CHECK (watch the SELECT tab pose readout): push the robot forward ->
// pods Y must increase; rotate/push so the horizontal wheel rolls right ->
// X term must behave. If an axis moves backward, negate that port.
inline constexpr int VERTICAL_POD_PORT = -drive_bringup::pending::verticalPodPort; // P12 reversed: forward is +Y at heading 0
inline constexpr int HORIZONTAL_POD_PORT = drive_bringup::pending::horizontalPodPort; // P18, not reversed: flipped after the rebuild check (was -18)

inline constexpr float POD_WHEEL_DIAMETER = 1.99; // in, measured (2" wheels)
// Wheel contact points from the rotation center, in inches. +X right,
// +Y forward (away from the claw). LemLib compensates only the distance
// perpendicular to each wheel's rolling direction, not the radial distance.
// MEASURE: run "Pod Offset Spin" (one full turn in place). The RESULTS tab
// shows both offsets worked out from raw pod travel; average three runs and
// type them in here.
// CHECK: run the "Turn 180 CW" benchmark from rest. A correct pair ends at
// about (0, 0). If it ends at (x, y), the true values are
//   VERTICAL_POD_OFFSET - x/2   and   HORIZONTAL_POD_OFFSET - y/2
// (holds for any sign convention; average three runs, end heading near 180).
// Previous setup: spin measured (0.00, +4.52) and (+0.01, +4.60).
// Current settings are the team-confirmed mounting offsets.
inline constexpr float VERTICAL_POD_OFFSET = 0.375f; // X: right
inline constexpr float VERTICAL_POD_Y = -1.875f;     // Y: behind, mounting reference only
inline constexpr float HORIZONTAL_POD_OFFSET = 5.0f; // Y: forward

// true: use the configured pod offsets for autonomous navigation.
// false blocks every chassis motion except the in-place calibration benchmarks.
inline constexpr bool ODOMETRY_GEOMETRY_VALIDATED = true;
// Start read-only raw tracking/display, NOT acceptance of geometry or
// permission to run match/Skills navigation routines. Never launches motion.
inline constexpr bool ODOMETRY_CALIBRATION_ENABLED = true;
inline constexpr bool WALL_GEOMETRY_VALIDATED = false;

// ---------------------------------------------------------------------------
// Distance sensors (wall localization) — 4x, one per side
// ---------------------------------------------------------------------------
// Mount frame: robot frame (see top of file). `angle` is where the sensor
// POINTS: 0 = forward, 90 = right, 180 = backward, 270 (or -90) = left.
// (x, y) is where the sensor OPTICAL FACE sits relative to the tracking
// center. Measure with a ruler to the sensor lens, not the plastic housing.
// `height` is the lens height off the foam tiles — it decides which field
// obstructions (goals, toggles) can block the beam. MEASURE ALL OF THESE.
struct DistanceMount {
        int port; // 0 = sensor not installed (slot disabled)
        float x; // in, + right of tracking center
        float y; // in, + forward of tracking center
        float angle; // deg, direction the beam points, CW from robot forward
        float height; // in, lens height above the tiles
};

// Index into DISTANCE_SENSORS — keep this order everywhere.
enum DistanceSensorId { DS_FRONT = 0, DS_BACK, DS_LEFT, DS_RIGHT, DS_COUNT };

// The front, right and back offsets are measured on the rebuilt robot.
// The disabled left mount is historical.
// Heights are still 0: measure lens-to-tile for obstruction checks.
// Port 0 disables a slot;
// main.cpp does NOT construct a PROS device for a disabled slot.
inline constexpr DistanceMount DISTANCE_SENSORS[DS_COUNT] = {
    // port   x     y     angle  height
    {1, 0.0, 3.0, 0, 0}, // FRONT — P1, lens 3.0" ahead of tracking center (tape-checked 2026-12-23); start Y reset only
    {10, -4.6875f, -1.375f, 180, 0}, // BACK — P10; assumed straight back, lens height unmeasured
    {0, -5.25, 0.0, 270, 0}, // LEFT  — lens 5.25" left of tracking center
    {5, 5.0625f, 2.75f, 90, 0}, // RIGHT — P5, lens height still unmeasured
};

// Shared reference point for the one-point range calibrations at the Skills dock.
// Route pose (58.75, -13, 0°) uses a Y origin 48 in south of field center.
// These calibrations do NOT validate the general wall map or continuous tracker.
namespace skills_dock_reference {
inline constexpr float referenceXIn = 58.75f;
inline constexpr float fieldYIn = -61.0f;
inline constexpr float maxPriorXErrorIn = 8.0f;
}

namespace right_dock_reset {
inline constexpr float referenceRangeMm = 179.0f; // Robot square to the east wall.
inline constexpr float maxPriorYErrorIn = 3.0f;
inline constexpr float maxResultXErrorIn = 6.0f;
}

namespace back_dock_reset {
inline constexpr float referenceRangeMm = 220.0f; // At (58.75, -13, 0°) in the Skills route frame.
inline constexpr float maxPriorYErrorIn = 8.0f; // Y may drift before this reset.
inline constexpr float maxResultYErrorIn = 6.0f;
}

inline constexpr const char* DISTANCE_SENSOR_NAMES[DS_COUNT] = {"F", "B", "L", "R"};

// Readings outside this window are discarded (mm -> inches already applied).
inline constexpr float DISTANCE_MIN_RANGE = 1.5; // in, below this the sensor is unreliable
inline constexpr float DISTANCE_MAX_RANGE = 78.0; // in, ~2 m sensor limit

// Minimum V5 distance sensor confidence (0-63) to accept a reading.
inline constexpr int DISTANCE_MIN_CONFIDENCE = 45;

// ---------------------------------------------------------------------------
// Wall localizer gates
// ---------------------------------------------------------------------------
// Hard resets (setPose-style snaps) demand near-perpendicular beams, like the
// old 8-degree guard. The continuous tracker tolerates more because it weights
// by expected noise instead of trusting a single sample.
inline constexpr float RESET_MAX_INCIDENCE = 10.0; // deg, hard snap resets
inline constexpr float TRACK_MAX_INCIDENCE = 22.0; // deg, continuous Kalman updates

// Reject wall hits that land within this margin of a modeled obstruction edge
// (toggle ends, loader edges) — the beam cone straddles two surfaces there.
inline constexpr float OBSTRUCTION_EDGE_MARGIN = 2.5; // in

// ---------------------------------------------------------------------------
// Distance-sensor odometry (Kalman wall-tracker)
// ---------------------------------------------------------------------------
namespace kalman {
// Process noise: how fast we lose confidence in dead reckoning.
// P += (DIST_NOISE * |delta distance|)^2 + (TURN_NOISE * |delta heading deg|)^2 + BASE
inline constexpr float BASE_NOISE = 0.0004; // in^2 per 10ms step (sensor jitter floor)
inline constexpr float DIST_NOISE = 0.05; // fraction of distance traveled
inline constexpr float TURN_NOISE = 0.015; // in per degree turned (turning scrubs omnis)

// Measurement noise: sigma = R_BASE + R_PER_INCH * reading + R_PER_DEG * incidence
inline constexpr float R_BASE = 0.5; // in
inline constexpr float R_PER_INCH = 0.008; // grows with distance to wall
inline constexpr float R_PER_DEG = 0.05; // grows with beam incidence angle

// Innovation gate: reject a measurement whose disagreement exceeds
// max(GATE_FLOOR, GATE_SIGMA * sqrt(P + R^2)). The sqrt term auto-loosens the
// gate while the filter is still converging.
inline constexpr float GATE_FLOOR = 6.0; // in
inline constexpr float GATE_SIGMA = 4.0;

inline constexpr int UPDATE_PERIOD_MS = 10;
} // namespace kalman

// Legacy lift.hpp/lift.cpp and their presets are excluded from the build.
// Active cascade height conversion is configured in subsystems/cascade_config.hpp.

// ---------------------------------------------------------------------------
// Match setup jig (SELECT tab, ZERO button)
// ---------------------------------------------------------------------------
// Put the robot's reference corner on the field origin facing 180 (south),
// press ZERO, then push the robot to its real starting spot. Odometry tracks
// the push, so the auton starts from wherever the robot ends up instead of a
// pose hard-coded in the route. These are where the TRACKING CENTER sits in
// the field frame (inches) while the robot is in the jig.
// Measured 2026-10-15: tracking center 7.25 in east and 7.75 in south of
// the reference corner with the robot facing south.
inline constexpr float SETUP_CENTER_X = 7.25;
inline constexpr float SETUP_CENTER_Y = -14.25; // re-measured 2026-10-15
inline constexpr float SETUP_HEADING = 180; // deg, robot faces south in the jig

// ---------------------------------------------------------------------------
// Driver control
// ---------------------------------------------------------------------------
/**
 * The current milestone supports only SPLIT_ARCADE: left Y throttle, right X
 * steer. The team's alternative names are retained for future work; main.cpp
 * rejects other settings at compile time rather than silently ignoring them.
 */
enum class DriveScheme { ARCADE_LEFT, ARCADE_RIGHT, SPLIT_ARCADE, TANK };

// Current driver loop explicitly preserves split arcade; alternatives are deferred.
inline constexpr DriveScheme DRIVE_SCHEME = DriveScheme::SPLIT_ARCADE;

inline constexpr int JOYSTICK_DEADBAND = drive_bringup::throttleDeadband; // out of 127, applied to throttle

// SELECT-tab RUN/STOP: run the selected routine without a field (see
// robot/mode.hpp). OFF for now; flip to true to show the button again.
inline constexpr bool SCREEN_RUN_ENABLED = true;

} // namespace cfg
