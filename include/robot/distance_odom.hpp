#pragma once

/**
 * @file distance_odom.hpp
 *
 * Kalman wall-tracker: continuous odometry from the 4 distance sensors,
 * WITHOUT the tracking-wheel pods. This is the experimental estimator we are
 * evaluating against pod odometry this season.
 *
 * How it works, per 10 ms step:
 *   PREDICT — dead-reckon from the drive motor encoders (average of both
 *   sides = centerline arc) using the IMU for heading. Position uncertainty P
 *   grows with distance driven and degrees turned (omnis scrub when turning).
 *   CORRECT — each distance sensor is passed through the wall localizer
 *   (robot/wall_localizer.hpp). A validated reading observes the robot's
 *   absolute X or Y; a 1-D Kalman update per axis blends it in, weighted by
 *   the expected noise of that particular reading (distance + incidence).
 *   An innovation gate throws out readings that disagree wildly with the
 *   current estimate (opponent robot / Cup / Pin in the beam).
 *
 * The tracker NEVER writes to the LemLib pose — motion control keeps running
 * on the pods. Read both and compare on the brain screen (Compare tab).
 *
 * Heading comes from the IMU alone (sensors can't observe heading), so IMU
 * drift is shared by both estimators. That is fine for a comparison: any
 * difference between the two poses is position estimation, not heading.
 */

#include "lemlib/pose.hpp"
#include "pros/distance.hpp"
#include "pros/imu.hpp"
#include "pros/motor_group.hpp"
#include "pros/rtos.hpp"
#include "robot/config.hpp"
#include "robot/wall_localizer.hpp"

class DistanceOdom {
    public:
        /** Per-sensor diagnostics for the Compare screen. */
        struct SensorDiag {
                wallloc::Observation obs; // last observation attempt
                bool accepted = false; // passed the innovation gate?
                float innovation = 0; // in, measurement - estimate
                uint32_t nAccepted = 0; // counters since resetStats()
                uint32_t nAttempted = 0; // attempts with a beam on a wall (not Disabled)
        };

        /** Divergence statistics vs pod odometry, updated every step. */
        struct Divergence {
                float dx = 0, dy = 0; // in, distance-odom minus pods, current
                float dist = 0; // in, euclidean, current
                float maxDist = 0; // in, worst since resetStats()
                float rms = 0; // in, RMS since resetStats()
        };

        DistanceOdom(pros::Imu* imu, pros::MotorGroup* leftMotors, pros::MotorGroup* rightMotors,
                     pros::Distance* const sensors[cfg::DS_COUNT]);

        /** Start the 10 ms tracking task. Call once, after the IMU calibrates. */
        void start();

        /** Set the tracker's pose (same frame + units as chassis.setPose). */
        void setPose(float x, float y, float thetaDeg);

        /** Copy the current LemLib (pod) pose into the tracker — quick way to
         * start a comparison from a known-equal state. */
        void syncToPods();

        /** Stationary hard reset from the walls, like wallloc::resetFromWalls
         * but applied to this tracker's own estimate. Returns axes corrected. */
        int snapToWalls(uint8_t mask = wallloc::ALL_SENSORS);

        lemlib::Pose getPose(); // x, y in inches, theta in degrees (compass)
        Divergence getDivergence();
        SensorDiag getDiag(int sensorId);
        float getVariance(); // in^2, current per-axis P (avg of x and y)
        bool isStationary(); // true when |v| and |omega| are near zero

        /** Zero the divergence stats + acceptance counters. */
        void resetStats();

    private:
        void step();
        [[noreturn]] static void taskEntry(void* self);

        pros::Imu* imu;
        pros::MotorGroup* left;
        pros::MotorGroup* right;
        pros::Distance* sensors[cfg::DS_COUNT];

        pros::Mutex mutex;
        pros::Task* task = nullptr;

        // state (guarded by mutex)
        float x = 0, y = 0; // in
        float headingOffset = 0; // deg, added to imu rotation
        float px = 4.0f, py = 4.0f; // in^2, per-axis variance (starts unconverged)
        SensorDiag diag[cfg::DS_COUNT];
        Divergence div;
        double divSumSq = 0;
        uint64_t divN = 0;

        // dead-reckoning memory
        bool primed = false;
        float prevLeftIn = 0, prevRightIn = 0, prevHeadingDeg = 0;
        float speedEma = 0, omegaEma = 0; // in/s, deg/s

        float motorGroupInches(pros::MotorGroup* group) const;
        float rawHeading() const; // deg, imu rotation + offset
};

// the single instance, constructed in main.cpp with the real devices
extern DistanceOdom distanceOdom;
