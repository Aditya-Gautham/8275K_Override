#pragma once
// =====================================================================
//  COMPETITION SETTINGS  -  the only file to touch between matches
// =====================================================================
//
// Which auton runs when the field enables autonomous (and when RUN is held
// on the brain). Copy a name EXACTLY as it appears in AUTON_LIST at the
// bottom of src/autons.cpp. Current options:
//
//   "Solo AWP"   "Elims Opener"   "Left Qual"   "Right Qual"
//   "Skills"     "Prog Skills"    "None"
//
inline constexpr const char* COMP_AUTON = "Elims Opener";

// true  = always run COMP_AUTON. Tapping routines on the brain SELECT tab
//         does nothing, so nobody can change it by accident in the queue.
// false = the SELECT tab chooses, starting on COMP_AUTON.
inline constexpr bool COMP_LOCK_AUTON = true;

// Setup session: open ALIGN in normal driver control and ignore both joysticks.
// Mechanism buttons remain active. Set false before normal driver competition use.
// Field autonomous selection above is unchanged; screen RUN is blocked in this mode.
inline constexpr bool DRIVER_SETUP_ALIGNMENT = true;
