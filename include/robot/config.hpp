#pragma once

/**
 * @file config.hpp
 *
 * Single source of truth for ROBOT HARDWARE configuration.
 * Every port, dimension, and sensor mount lives here — nowhere else.
 *
 * !!! VERIFY EVERY PORT against the Override drivetrain wiring before driving.
 * Ports were carried over from the Push Back bot where the device still exists;
 * new devices (back distance sensor) were assigned to known-free ports.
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
// MIDDLE MOTORS (ports 7 and 6) ARE 5.5W — 4x11W + 2x5.5W = the 55W
// drivetrain cap (rule R11). 5.5W motors misreport encoder position inside
// motor groups (LemLib issue #186), so everything that MEASURES distance uses
// the 11W-only TRACKING_MOTOR_PORTS groups below; all 6 still DRIVE.
inline constexpr int8_t LEFT_MOTOR_PORTS[] = {-3, -7, -5}; // front, middle(5.5W), back
inline constexpr int8_t RIGHT_MOTOR_PORTS[] = {2, 6, 10}; // front, middle(5.5W), back

constexpr std::int8_t INTAKE_MOTOR_PORT = -20; // <-- set to your actual port
// Cascade lift: TWO motors facing opposite ways, so one is reversed (negative).
// Positive power must RAISE the lift. If L1 lowers it, flip BOTH signs. If the
// motors fight each other (lift barely moves, both get hot), flip ONE sign.
inline constexpr std::int8_t CASCADE_MOTOR_PORTS[] = {15, -16};
constexpr std::int8_t WRIST_MOTOR_PORT = 14; // 5.5W motor — <-- PLACEHOLDER (16 is the 2nd cascade motor)
constexpr std::int8_t KLAW_MOTOR_PORT = 17; // 5.5W motor — <-- set to your actual port


// 11W motors only (front + back of each side) — used for odometry math when the
// pods are off, and by distanceOdom. Never for driving. Must match the
// front/back entries of the *_MOTOR_PORTS arrays above, same signs.
inline constexpr int8_t LEFT_TRACKING_MOTOR_PORTS[] = {-3, -5};
inline constexpr int8_t RIGHT_TRACKING_MOTOR_PORTS[] = {2, 10};

inline constexpr float TRACK_WIDTH = 10.75; // in, left wheels to right wheels
inline constexpr float DRIVE_WHEEL_DIAMETER = 2.75; // in, lemlib::Omniwheel::OLD_325
inline constexpr float DRIVE_WHEEL_RPM = 450; // wheel rpm (600 rpm blue carts, geared down)
inline constexpr float MOTOR_CARTRIDGE_RPM = 600; // blue cartridges
inline constexpr float HORIZONTAL_DRIFT = 2; // lemlib: 2 = all omnis, 8 = traction

// ---------------------------------------------------------------------------
// Odometry pods + IMU
// ---------------------------------------------------------------------------
inline constexpr int IMU_PORT = 8;

// IMU scale calibration. Spin the robot exactly 10 full turns by hand and
// type in what the IMU reported (PREMATCH tab shows "raw"). Every heading read
// in the project is multiplied by 3600 / this number, so the error cancels
// everywhere: odometry, every turn/drive motion, distance odom, Drive Diag.
// Measured 2026-10-07: heading showed 28 after 10 real turns -> read high by 28.
// Re-measure after any IMU remount.
inline constexpr float IMU_DEG_PER_10_TURNS = 3600;
inline constexpr float IMU_SCALE = 3600.0f / IMU_DEG_PER_10_TURNS;

// true: LemLib odometry = vertical + horizontal pods + IMU (normal).
// false: pods off the robot — falls back to the 11W tracking motor groups + IMU
// (no horizontal wheel -> sideways drift is invisible, expect lower accuracy).
inline constexpr bool PODS_INSTALLED = true;

// Negative port = rotation sensor reversed.
// POD DIRECTION CHECK (watch the COMPARE tab pose): push the robot forward ->
// pods Y must increase; rotate/push so the horizontal wheel rolls right ->
// X term must behave. If an axis moves backward, negate that port.
inline constexpr int VERTICAL_POD_PORT = 1;
inline constexpr int HORIZONTAL_POD_PORT = 9;

inline constexpr float POD_WHEEL_DIAMETER = 1.99; // in, measured (2" wheels)
inline constexpr float VERTICAL_POD_OFFSET = -0.95; // in, left of tracking center = negative
inline constexpr float HORIZONTAL_POD_OFFSET = -0.8; // in, behind tracking center = negative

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

// VERIFY ports: 17 is also the klaw, 3 and 2 are drive motors — these sensors
// will read NOT DETECTED on PREMATCH until they get their own ports.
// Planar offsets measured 2026-08-08. Heights are still the 6.0 placeholder —
// measure lens-to-tile when convenient (they only gate obstruction modeling).
inline constexpr DistanceMount DISTANCE_SENSORS[DS_COUNT] = {
    // port   x      y      angle   height
    {17, 0.0, -0.75, 0, 6.0}, // FRONT — lens 0.75" behind tracking center
    {18, 0.0, -3.0, 180, 6.0}, // BACK  — lens 3" behind tracking center
    {3, -5.75, 0.0, 270, 6.0}, // LEFT  — lens 5.75" left of tracking center
    {2, 5.25, 0.0, 90, 6.0}, // RIGHT — lens 5.25" right of tracking center
};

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

// ---------------------------------------------------------------------------
// Cascade lift — autonomous height presets (robot/lift.hpp)
// ---------------------------------------------------------------------------
// Position comes from a ROTATION SENSOR on the cascade (not the motor encoder,
// which loses track when the chain/string slips or the motor is swapped).
// Negative port = sensor reversed: raising the lift must make the reading go UP.
inline constexpr int LIFT_ROTATION_PORT = 19;

// Heights are rotation-sensor degrees above the bottom hard stop (the lift
// must be fully down when the program starts — that's where zero is taken).
// To find a height: drive the lift there with L1/L2 and read the "Lift rot"
// row on the PREMATCH tab.
//
// ALL HEIGHTS BELOW ARE PLACEHOLDERS. Add a row = add a name to LiftHeight and
// a value at the same position in LIFT_HEIGHT_DEG.
enum class LiftHeight {
    DOWN, // bottom hard stop
    CARRY, // holding a pin while driving — low for a stable center of mass
    GRAB_PIN_FLOOR, // claw lined up with a pin standing on the tiles
    GRAB_PIN_STACKED, // claw lined up with a pin sitting on top of another object
    DROP_ALLIANCE_GOAL, // pin clears the top of an alliance goal (3.25")
    DROP_SHORT_GOAL, // pin clears the top of a neutral short goal (5.8")
    DROP_TALL_GOAL, // pin clears the top of the tall midfield goal (8.7")
    COUNT
};

inline constexpr float LIFT_HEIGHT_DEG[int(LiftHeight::COUNT)] = {
    0, // DOWN
    150, // CARRY              PLACEHOLDER
    40, // GRAB_PIN_FLOOR      PLACEHOLDER
    300, // GRAB_PIN_STACKED   PLACEHOLDER
    450, // DROP_ALLIANCE_GOAL PLACEHOLDER
    700, // DROP_SHORT_GOAL    PLACEHOLDER
    1000, // DROP_TALL_GOAL    PLACEHOLDER
};

// same order as LiftHeight — shown in the telemetry log and the Lift Test auton
inline constexpr const char* LIFT_HEIGHT_NAMES[int(LiftHeight::COUNT)] = {
    "DOWN",           "CARRY",           "GRAB_PIN_FLOOR", "GRAB_PIN_STACKED", "DROP_ALLIANCE_GOAL",
    "DROP_SHORT_GOAL", "DROP_TALL_GOAL",
};

// P-only position control: power = LIFT_KP * error, never weaker than
// LIFT_MIN_SPEED_UP / _DOWN (so it can't stall just short), never stronger than
// LIFT_MAX_SPEED. Inside LIFT_TOLERANCE_DEG the motor stops and HOLD brakes.
inline constexpr float LIFT_KP = 1.0; // power (0-127) per degree of error — TUNE
inline constexpr float LIFT_MIN_SPEED_UP = 35; // 0-127 — TUNE: enough to beat gravity
inline constexpr float LIFT_MIN_SPEED_DOWN = 20; // 0-127 — TUNE: gravity helps, so lower
inline constexpr float LIFT_MAX_SPEED = 127; // 0-127
inline constexpr float LIFT_TOLERANCE_DEG = 10; // close enough = arrived

// ---------------------------------------------------------------------------
// Driver control
// ---------------------------------------------------------------------------
/**
 * Joystick layout — change DRIVE_SCHEME and rebuild to switch:
 *   ARCADE_LEFT   single stick: left Y = throttle, left X = steer (default)
 *   ARCADE_RIGHT  single stick: right Y = throttle, right X = steer
 *   SPLIT_ARCADE  left Y = throttle, right X = steer
 *   TANK          left Y = left side, right Y = right side
 */
enum class DriveScheme { ARCADE_LEFT, ARCADE_RIGHT, SPLIT_ARCADE, TANK };

inline constexpr DriveScheme DRIVE_SCHEME = DriveScheme::ARCADE_LEFT;

inline constexpr int JOYSTICK_DEADBAND = 7; // out of 127, applied to throttle

} // namespace cfg