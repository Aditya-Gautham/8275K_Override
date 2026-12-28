#pragma once
#include <atomic>
// =====================================================================
//  COMPETITION SETTINGS  -  the only file to touch between matches
// =====================================================================
//
// Which auton runs when the field enables autonomous (and when RUN is held
// on the brain). Copy a name EXACTLY as it appears in AUTON_LIST at the
// bottom of src/autons.cpp. Current options:
//
//   "Solo AWP"   "Solo AWP 2"   "farSideTwoGoal"   "farSideCap"   "farSideTwoPinCap"   "Four Pin"
//   "Elims Opener"   "Left Qual"   "Right Qual"
//   "Skills"     "Prog Skills"    "Skills Pursuit"   "PID Tuning"   "None"
//   "Cascade Breakaway"  (bench only; competition switch required, no chassis motion)
//   "Drive Motor Bench"  (lifted wheels only; competition switch required)
//
inline constexpr const char* COMP_AUTON = "farSideTwoPinCap"; // the autonomous routine run in a real match

// true  = always run COMP_AUTON. Tapping routines on the brain SELECT tab
//         does nothing, so nobody can change it by accident in the queue.
// false = the SELECT tab chooses, starting on COMP_AUTON.
inline constexpr bool COMP_LOCK_AUTON = false;

// Brain SELECT and the optical toggle share this setting. True=red, false=blue.
inline std::atomic<bool> AUTON_ALLIANCE_RED {true};

// DRIVER SKILLS: with a field connected and no autonomous period yet this
// power cycle, driver control starts by running this routine. The driver
// presses A at any time to take over; control also returns to the driver as
// soon as the routine ends. Without a field (practice), press X in driver to
// start it. "" turns this off. A real match is unaffected because its
// autonomous period runs first.
inline constexpr const char* DRIVER_SKILLS_AUTON = "Four Pin";

// Setup alignment inside THIS program (ALIGN tab, joysticks ignored). Normally
// false: the slot-8 program in tools/auton_setup_recorder is the setup tool,
// so the match program always drives. Set true only to debug the ALIGN tab.
inline constexpr bool DRIVER_SETUP_ALIGNMENT = false;
