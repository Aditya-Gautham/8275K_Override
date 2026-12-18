#include <cassert>
#include <cmath>
#include <cstdio>
#include <initializer_list>
#include "robot/pod_spin.hpp"
using namespace pod_spin;
static bool near(float a, float b, float tol = 1e-3f) { return std::fabs(a - b) < tol; }
// What the wheels read after spinning `deg` clockwise with true offsets (v, h),
// plus an optional straight push (forward, right) that LemLib sees as pure travel.
static Sample spun(Sample start, float deg, float v, float h, float forward = 0, float right = 0) {
    const float rad = deg * 3.14159265358979323846f / 180.0f;
    start.verticalIn += -v * rad + forward;
    start.horizontalIn += -h * rad + right;
    start.headingDeg += deg;
    return start;
}
int main() {
    const Sample start{12.5f, -3.25f, 47.0f, true}; // arbitrary non-zero readings and heading
    // one full turn recovers the offsets: no cancellation over 360
    auto r = solve(start, spun(start, 360, -0.5f, 4.25f));
    assert(r.valid && near(r.turnedDeg, 360) && near(r.verticalOffset, -0.5f) && near(r.horizontalOffset, 4.25f));
    // half turn, several turns and counter-clockwise all agree
    for (float deg : {180.0f, 720.0f, 1800.0f, -360.0f}) {
        r = solve(start, spun(start, deg, 1.2f, -2.75f));
        assert(r.valid && near(r.verticalOffset, 1.2f) && near(r.horizontalOffset, -2.75f));
    }
    // one inch of drift along a wheel costs 1 / (2 pi) = 0.159 in over one turn, less over more
    r = solve(start, spun(start, 360, -0.5f, 4.25f, 1.0f, 0));
    assert(near(r.verticalOffset, -0.5f - 0.159f, 2e-3f) && near(r.horizontalOffset, 4.25f));
    r = solve(start, spun(start, 1800, -0.5f, 4.25f, 1.0f, 0));
    assert(std::fabs(r.verticalOffset + 0.5f) < 0.04f);
    // too little rotation or bad samples: no result
    assert(!solve(start, spun(start, 45, -0.5f, 4.25f)).valid);
    Sample bad = start; bad.valid = false;
    assert(!solve(bad, spun(start, 360, 0, 0)).valid && !solve(start, bad).valid);
    Sample nan = spun(start, 360, 0, 0); nan.headingDeg = NAN;
    assert(!solve(start, nan).valid);
    std::puts("Pod spin: offsets from raw travel over 180/360/multi-turn, drift sensitivity, rejection PASS");
}
