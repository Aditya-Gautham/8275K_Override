#pragma once

#include "robot/competition.hpp" // COMP_AUTON / COMP_LOCK_AUTON: edit that file at a comp

/**
 * @file autons.h
 *
 * Override (2026-27) autonomous routines. Routines register themselves in
 * AUTON_LIST (autons.cpp); the brain-screen SELECT tab and autonomous()
 * dispatch from that one table — never edit main.cpp to change autons again.
 */

struct AutonRoutine {
        const char* name; // shown on the selector button
        void (*run)(); // the routine
        // true: the routine calls chassis motions directly, so runRoutine runs
        // it on the motion worker (motiontest::runAuton) — motions only drive
        // the robot from there. false: it runs its own motiontest sequence
        // (benchmarks) or needs no worker (None, Drive Diag).
        bool worker = true;
        bool fieldOnlyLiftTest = false; // No driver launch, chassis worker or match mechanisms.
        // In-place turn benchmark used to validate pod offsets: may run while
        // cfg::ODOMETRY_GEOMETRY_VALIDATED is false (calibration odometry only).
        bool calibrationBenchmark = false;
};

extern const AutonRoutine AUTON_LIST[];
extern const int AUTON_COUNT;
// The routine to run comes from robot/competition.hpp (COMP_AUTON), found
// by name so reordering or removing entries in AUTON_LIST never changes it.
inline constexpr const char* DEFAULT_AUTON_NAME = COMP_AUTON;
int defaultAutonIndex(); // index of DEFAULT_AUTON_NAME in AUTON_LIST, 0 (None) if missing
int autonIndexByName(const char* name); // 0 (None) if missing

/** Dispatch the enabled-autonomous test through the owned motion runner and evidence logger. */
void runRoutine(int index);
void cancelRoutine(); // clear supervisor ownership when an enabled callback ends

// match autons
void elims();
void soloAWP();
void farSideTwoGoal();
void farSideCap();
void farSideTwoPinCap();
void soloAWP2();
void leftQual();
void rightQual();

// skills
void skills();
void progSkills();
void skillsPursuit();
// Run Four Pin, drain its final drive motion, and restore synchronous Skills
// calls without resetting the actual pose. Autonomous route context only.
bool runFourPinSkillsOpener();

// test / diagnostic routines
void pidTuning();
void forward48();
void turn90();
void turn180();
void podOffsetSpin(); // 360 CW in place; measures both pod offsets from raw wheel travel
void turn135();
void turn45();
void swingBenchmark();
void purePursuitBenchmark();
void compareDrive();
void driveDiag();
void autonNone();
