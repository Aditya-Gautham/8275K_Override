#pragma once

/**
 * @file wall_localizer.hpp
 *
 * Turns one V5 distance-sensor reading into one validated observation of the
 * robot's absolute X or Y coordinate, using the Override field model.
 *
 * This is the single source of truth for wall math. Both consumers use it:
 *   - resetFromWalls(): stationary hard resets in autons (replaces last
 *     season's resetPositionLeft/Right/Front + Always + Skills variants)
 *   - DistanceOdom: the continuous Kalman wall-tracker
 *
 * Pipeline per reading: range/confidence gates -> raycast from the sensor's
 * world pose to the nearest wall -> incidence-angle gate -> reject hits on
 * Toggles/loaders/goals -> invert to a robot-center coordinate + noise sigma.
 */

#include "pros/distance.hpp"
#include "robot/config.hpp"
#include "robot/field.hpp"

namespace lemlib {
class Chassis;
} // namespace lemlib

namespace wallloc {

enum class Status : uint8_t {
    OK = 0,
    Disabled, // no sensor in this slot (port 0)
    NoReading, // unplugged sensor or nothing in view
    OutOfRange, // reading outside [DISTANCE_MIN_RANGE, DISTANCE_MAX_RANGE]
    LowConfidence, // sensor's own confidence below DISTANCE_MIN_CONFIDENCE
    BadIncidence, // beam too oblique to the wall to trust
    ToggleSpan, // beam would land on a Toggle (angled faces, do not trust)
    Obstructed, // beam would land on a loader / EXTRA_OBSTRUCTIONS span
    BlockedByGoal, // beam passes through a goal footprint below goal height
    OffField, // raycast failed (pose estimate is badly wrong)
};

/** short label for the brain screen, e.g. "OK", "TOG", "GOAL" */
const char* statusLabel(Status s);

/** One validated observation of the robot's absolute X or Y coordinate. */
struct Observation {
        Status status = Status::Disabled;
        bool isX = false; // true: `value` observes pose.x, false: pose.y
        float value = 0; // in, robot-center coordinate implied by the reading
        float sigma = 0; // in, 1-sigma measurement noise estimate
        float measured = 0; // in, raw sensor reading (diagnostics)
        float incidence = 0; // deg, beam angle vs wall normal (diagnostics)
        field::Wall wall = field::WALL_NONE; // wall the beam hit

        bool ok() const { return status == Status::OK; }
};

/** Exact median observations used by one reset, not a second diagnostic read. */
struct ResetReport {
        uint8_t sensorMask = 0;
        Observation observations[cfg::DS_COUNT] {};
};

/**
 * @brief Compute the observation one distance sensor makes, assuming the
 * robot is at (poseX, poseY, headingDeg).
 *
 * @param mount mounting description from cfg::DISTANCE_SENSORS
 * @param sensor the pros device (may be nullptr)
 * @param maxIncidenceDeg gate on beam obliqueness (RESET_MAX_INCIDENCE for
 *        hard resets, TRACK_MAX_INCIDENCE for the continuous tracker)
 * @param clearWallVerified true only at an operator-verified clear-wall stop;
 *        bypasses the placeholder obstacle map, NOT range/confidence/angle gates.
 */
Observation observe(const cfg::DistanceMount& mount, pros::Distance* sensor, float poseX,
                    float poseY, float headingDeg, float maxIncidenceDeg,
                    bool clearWallVerified = false);

/**
 * @brief Median-of-N version of observe() for stationary hard resets.
 * Blocks for roughly samples * periodMs. Status is OK only if a majority of
 * samples individually validated against the same wall.
 */
Observation observeMedian(const cfg::DistanceMount& mount, pros::Distance* sensor, float poseX,
                          float poseY, float headingDeg, float maxIncidenceDeg, int samples = 5,
                          int periodMs = 12, bool clearWallVerified = false);

/** Arithmetic mean of validated ranges to the same wall, for a stationary
 * reset. Like observeMedian(), requires a majority of clean samples. */
Observation observeMean(const cfg::DistanceMount& mount, pros::Distance* sensor, float poseX,
                        float poseY, float headingDeg, float maxIncidenceDeg, int samples = 5,
                        int periodMs = 20, bool clearWallVerified = false);

// Local five-read X calibration only for the east Skills dock. Arguments are
// in the field-center frame. It does not enable the general wall tracker.
Observation observeRightDockX(pros::Distance* sensor, float poseX, float poseY,
                              float headingDeg, float maxIncidenceDeg);
// Y-only south-wall observation at the same dock. Disabled until calibrated.
Observation observeBackDockY(pros::Distance* sensor, float poseX, float poseY,
                             float headingDeg, float maxIncidenceDeg);
// Y-only south-wall observation from the front sensor at a start that faces
// the south wall. Runs every range/confidence/angle/obstruction check of
// observe(); it does not need, and does not enable, the general wall map.
Observation observeFrontStartY(pros::Distance* sensor, float poseX, float poseY,
                               float headingDeg, float maxIncidenceDeg);
// Y-only observation from the right sensor, for when the robot's right side
// faces the south or north wall (heading near 90 or 270). Same checks as
// observe(); it does not need, and does not enable, the general wall map.
Observation observeRightWallY(pros::Distance* sensor, float poseX, float poseY,
                              float headingDeg, float maxIncidenceDeg);
// The same from the left sensor (left side facing the south or north wall).
// Returns a disabled observation while the LEFT slot has port 0.
Observation observeLeftWallY(pros::Distance* sensor, float poseX, float poseY,
                             float headingDeg, float maxIncidenceDeg);

// Every configured sensor at once, for a stationary reset of both axes. All
// sensors share ONE sample window, so it blocks about (samples - 1) * periodMs
// in total, not per sensor. Each result is the mean of that sensor's clean
// samples and is OK only if a majority were clean and hit the same wall. Same
// checks as observe(); it does not need, and does not enable, the general wall map.
void observeAllWalls(float poseX, float poseY, float headingDeg, float maxIncidenceDeg,
                     ResetReport& report, int samples = 3, int periodMs = 20);

/** Bitmask helpers for selecting sensors (indices from cfg::DistanceSensorId). */
inline constexpr uint8_t maskOf(int id) { return uint8_t(1u << id); }

inline constexpr uint8_t ALL_SENSORS = 0xFF;

/**
 * @brief Hard-reset the LemLib pose from the walls. Call while STATIONARY
 * (e.g. backed into a wall or matchloader) — it medians each sensor, fuses
 * agreeing observations per axis by inverse variance, and writes the pose
 * axis-isolated (heading is never touched; that belongs to the IMU).
 *
 * @param mask which sensors to use, e.g. maskOf(cfg::DS_LEFT) | maskOf(cfg::DS_BACK)
 * @param samples / periodMs median window per sensor (5 x 12 ms by default;
 *        routes use 3 x 10 ms to keep the pause short)
 * @param clearWallVerified caller has verified every SELECTED beam sees bare
 *        wall at this stop; do not use while moving or at arbitrary poses.
 * @param report optional copy of the observations actually used/rejected
 * @return number of axes actually corrected (0, 1 or 2)
 */
int resetFromWalls(uint8_t mask = ALL_SENSORS,
                   float maxIncidenceDeg = cfg::RESET_MAX_INCIDENCE,
                   int samples = 5, int periodMs = 12, bool clearWallVerified = false,
                   ResetReport* report = nullptr);

} // namespace wallloc
