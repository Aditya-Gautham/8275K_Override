#pragma once

// PROS motion output is [-127,127], NOT volts. PID uses the installed LemLib
// per-iteration convention. Distances: inches; headings: degrees; times: ms.
namespace motion_config {
struct Gains {
    float p, i, d, windup, smallError;
    int smallMs;
    float largeError;
    int largeMs;
    float slew;
};
// Default translation: tighter endpoint bands; PID, dwell times and slew unchanged.
inline constexpr Gains linear{4.1f, 0, 4, 0, 0.5f, 100, 0.75f, 300, 15};
inline constexpr Gains angular{1.09f, 0, 4, 5, 1, 100, 3, 200, 20};
inline constexpr Gains heading{1, 0, 30, 0, 1, 100, 2, 500, 0};
inline constexpr Gains linearCurve{4, 0, 4, 0, 1, 100, 3, 300, 15};
inline constexpr Gains angularShort{2.07f, 0, 11, 0, 2, 200, 4, 250, 20};
inline constexpr Gains angular135{1.69f, 0, 11, 0, 2, 200, 4, 250, 20};
inline constexpr Gains angular180{1.59f, 0, 11, 0, 2, 200, 4, 250, 20};
inline constexpr Gains headingCurve{3, 0, 30, 0, 1, 100, 2, 500, 0};
inline constexpr Gains turn(int selector) {
    return selector == 1 ? angularShort : selector == 2 ? angular135 :
           selector == 3 ? angular180 : angular;
}
inline constexpr Gains translation(int selector) { return selector == 0 ? linear : linearCurve; }
inline constexpr Gains steering(int selector) { return selector == 0 ? heading : headingCurve; }
inline constexpr int acquisitionMs = 250, handoffMs = 250, timeoutPauseMs = 500;
inline constexpr int sampleMs = 10, motorMs = 100, maxRunMs = 120000, maxSteps = 64;
// Manual lab testing: retain RESULTS, but do not allocate CSV buffers or start
// serial/sampling tasks. Set true only when returning to CSV characterization.
inline constexpr bool csvCaptureEnabled = false;
}
