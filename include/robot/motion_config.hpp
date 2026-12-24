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
// Default translation: team gains and endpoint bands from the pid baseline.
inline constexpr Gains linear{4.5f, 0, 4, 0, 1, 100, 3, 300, 15}; // lateral 0
inline constexpr Gains angular{1.22f, 0, 5, 5, 1, 100, 3, 200, 20}; // 0
inline constexpr Gains heading{0.32, 0, 30, 0, 1, 100, 2, 500, 0}; // lateral 0 
inline constexpr Gains linearCurve{4, 0, 4, 0, 1, 100, 3, 300, 15}; // lateral 1
inline constexpr Gains angularShort{1.52f, 0, 5.3, 5, 1, 100, 3, 200, 20}; // 1  
inline constexpr Gains angular135{1.11f, 0, 5, 5, 1, 100, 3, 200, 20}; // 2
inline constexpr Gains angular180{1, 0, 4.2, 5, 1, 100, 3, 200, 20}; // 3
inline constexpr Gains headingCurve{5, 0, 30, 0, 1, 100, 2, 500, 0}; // lateral 1
// moveToPoint pidSelector = 2: headingCurve with a stronger P, so it curves onto the line faster.
// Translation gains are the same as selector 1 (linearCurve).
inline constexpr Gains headingCurveExtreme{10, 0, 30, 0, 1, 100, 2, 500, 0}; // lateral 2
inline constexpr Gains turn(int selector) {
    return selector == 1 ? angularShort : selector == 2 ? angular135 :
           selector == 3 ? angular180 : angular;
}
inline constexpr Gains translation(int selector) { return selector == 0 ? linear : linearCurve; }
inline constexpr Gains steering(int selector) {
    return selector == 0 ? heading : selector == 2 ? headingCurveExtreme : headingCurve;
}
inline constexpr int acquisitionMs = 250, handoffMs = 250, timeoutPauseMs = 500;
inline constexpr int sampleMs = 10, motorMs = 100, maxRunMs = 120000, maxSteps = 64;
// Manual lab testing: retain RESULTS, but do not allocate CSV buffers or start
// serial/sampling tasks. Set true only when returning to CSV characterization.
inline constexpr bool csvCaptureEnabled = false;
}
