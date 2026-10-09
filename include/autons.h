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
};

extern const AutonRoutine AUTON_LIST[];
extern const int AUTON_COUNT;

/** Run AUTON_LIST[index] with telemetry logging around it (robot/telemetry.hpp). */
void runRoutine(int index);

// match autons
void soloAWP();
void leftQual();
void rightQual();

// skills
void skills();

// test / diagnostic routines
void compareDrive();
void driveDiag();
void liftTest();
void autonNone();
