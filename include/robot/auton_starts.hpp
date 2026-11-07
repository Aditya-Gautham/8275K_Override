#pragma once

/**
 * Route-frame start pose of each match/skills routine: where startPose() in
 * src/autons.cpp puts the tracking center. The slot-8 setup aligner reads this
 * table so the pose you are guided to is the one the selected route expects.
 *
 * Keep the numbers identical to the startPose() call in the routine;
 * tests/test_auton_starts.py fails if a row drifts from src/autons.cpp.
 */
namespace auton_starts {
struct Start {
    const char* name; // exactly as in AUTON_LIST
    double x, y, heading; // in, in, deg (0 = +Y, CW positive)
};
inline constexpr Start LIST[] = {
    {"Elims Opener", -6.55, -14, 139.32},
    {"Solo AWP", 5, -14.5, 180},
    {"Prog Skills", 33.5, 0, 90},
};
inline constexpr int COUNT = sizeof(LIST) / sizeof(LIST[0]);
} // namespace auton_starts
