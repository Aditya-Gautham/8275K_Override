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
// Negative port = motor reversed (PROS convention).
inline constexpr int8_t LEFT_MOTOR_PORTS[] = {-3, -16, -6};
inline constexpr int8_t RIGHT_MOTOR_PORTS[] = {1, 13, 2};

inline constexpr float TRACK_WIDTH = 11.3; // in, left wheels to right wheels
inline constexpr float DRIVE_WHEEL_DIAMETER = 3.25; // in, lemlib::Omniwheel::OLD_325
inline constexpr float DRIVE_WHEEL_RPM = 450; // wheel rpm (600 rpm blue carts, geared down)
inline constexpr float MOTOR_CARTRIDGE_RPM = 600; // blue cartridges
inline constexpr float HORIZONTAL_DRIFT = 2; // lemlib: 2 = all omnis, 8 = traction

// ---------------------------------------------------------------------------
// Odometry pods + IMU
// ---------------------------------------------------------------------------
inline constexpr int IMU_PORT = 7;

// Negative port = rotation sensor reversed.
inline constexpr int VERTICAL_POD_PORT = -17;
inline constexpr int HORIZONTAL_POD_PORT = -14;

inline constexpr float POD_WHEEL_DIAMETER = 1.99; // in, measured (2" wheels)
inline constexpr float VERTICAL_POD_OFFSET = -0.95; // in, left of tracking center = negative
inline constexpr float HORIZONTAL_POD_OFFSET = -3.5; // in, behind tracking center = negative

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

inline constexpr DistanceMount DISTANCE_SENSORS[DS_COUNT] = {
    // port   x      y      angle   height
    {9, 0.0, 6.0, 0, 6.0}, // FRONT  (VERIFY x/y/height)
    {15, 0.0, -6.0, 180, 6.0}, // BACK   (NEW SENSOR — set real port + mount)
    {20, -2.88, 0.0, 270, 6.0}, // LEFT   (VERIFY x/y/height)
    {8, 3.00, 0.0, 90, 6.0}, // RIGHT  (VERIFY x/y/height)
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
// Driver control
// ---------------------------------------------------------------------------
inline constexpr int JOYSTICK_DEADBAND = 7; // out of 127, applied to throttle

} // namespace cfg
