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
inline constexpr int DEFAULT_AUTON_INDEX = 5; // Elims Opener; enabled autonomous only.
inline constexpr int SWING_TEST_INDEX = 12; // Appended: existing selector indices stay unchanged.
inline constexpr int TURN_135_TEST_INDEX = 1; // Retained angular135 benchmark
inline constexpr int FORWARD_TEST_INDEX = 2; // Retained Forward 48 benchmark
inline constexpr int TURN_90_TEST_INDEX = 3; // Retained visually accurate 90-degree test
inline constexpr int TURN_180_TEST_INDEX = 4; // Retained angular180 benchmark
inline constexpr int ELIMS_OPENER_INDEX = 5; // Replaces the deferred 45-degree selector slot.
inline constexpr int SOLO_AWP_INDEX = 6; // Shares the imported AWP in the current Elims slot.

/** Dispatch the enabled-autonomous test through the owned motion runner and evidence logger. */
void runRoutine(int index);
void cancelRoutine(); // clear supervisor ownership when an enabled callback ends
bool routineReady(int index);

// match autons
void elims();
void soloAWP();
void leftQual();
void rightQual();

// skills
void skills();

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
