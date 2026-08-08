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

// match autons
void soloAWP();
void leftQual();
void rightQual();

// skills
void skills();

// test / tuning routines
void compareDrive();
void driveDiag();
void tuneLateral();
void tuneAngular();
void autonNone();
