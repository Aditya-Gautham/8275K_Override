#pragma once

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
};

extern const AutonRoutine AUTON_LIST[];
extern const int AUTON_COUNT;
inline constexpr int DEFAULT_AUTON_INDEX = 13; // Prog Skills (selector slot 13).

/** Dispatch the enabled-autonomous test through the owned motion runner and evidence logger. */
void runRoutine(int index);
void cancelRoutine(); // clear supervisor ownership when an enabled callback ends

// match autons
void elims();
void soloAWP();
void leftQual();
void rightQual();

// skills
void skills();
void progSkills();

// test / diagnostic routines
void forward48();
void turn90();
void turn180();
void turn135();
void turn45();
void swingBenchmark();
void compareDrive();
void driveDiag();
void autonNone();
