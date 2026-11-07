#include <cassert>
#include <cmath>
#include <cstdio>
#include "alignment.hpp"
using namespace setup_recorder;
Snapshot ideal(uint32_t time) {
    Snapshot s;
    s.timestampMs = time;
    s.x = 7.8; s.y = -14.5; s.heading = 215; s.poseValid = true;
    s.ranges[0] = {9999, false, false}; // front is not recorded for this setup s.ranges[1] = {9999, false, false};
    s.ranges[2] = {9999, false, false}; s.ranges[3] = {9999, true, true};
    return s;
}
int main() {
    Aligner a;
    auto s = ideal(0);
    assert(a.update(s).allInRange && !a.update(s).aligned);
    s.timestampMs = 499; assert(!a.update(s).aligned);
    s.timestampMs = 500; assert(a.update(s).aligned);
    s.timestampMs = 600; assert(a.update(s).alignedAtMs == 500);
    s.ranges[0] = {169, true, true}; // any front reading is ignored
    assert(a.update(s).aligned && a.update(s).checks[3].within);
    s.x = 8.4; // leaving X tolerance drops green and restarts the stable window
    assert(!a.update(s).aligned && !a.update(s).checks[0].within);
    s = ideal(1000); assert(!a.update(s).aligned);
    s.timestampMs = 1499; assert(!a.update(s).aligned);
    s.timestampMs = 1500; assert(a.update(s).aligned);
    s.ranges[1].connected = false;
    assert(a.update(s).aligned); // BACK is ignored, including missing/invalid readings.

    // Each row is required; BACK/LEFT/RIGHT extremes in ideal() have no influence.
    for (int row = 0; row < 3; ++row) {
        auto near = ideal(0), outside = near;
        if (row == 0) { near.x += .49; outside.x += .5001; } // .49: 7.8 + .5 is not exactly representable
        if (row == 1) { near.y -= .5; outside.y -= .5001; }
        if (row == 2) { near.heading += .9999; outside.heading += 1.0001; }
        if (row == 3) { near.ranges[0].mm += 10; outside.ranges[0].mm += 11; }
        Aligner test;
        assert(test.update(near).allInRange);
        assert(!test.update(outside).allInRange);
        assert(!test.update(outside).checks[row].within);
    }
    s = ideal(0); s.heading += 360;
    Aligner wrap; assert(wrap.update(s).allInRange);
    AlignmentTarget north; north.heading = 0;
    Aligner zero(north); s.heading = 359.5;
    assert(zero.update(s).checks[2].within && zero.update(s).checks[2].error == -.5);
    for (int bad = 2; bad < 4; ++bad) { // front readings cannot block; pose/heading still can
        s = ideal(0);
        if (bad == 2) s.poseValid = false;
        if (bad == 3) s.heading = unknown;
        Aligner test; assert(!test.update(s).allInRange);
        s.timestampMs = 500; assert(!test.update(s).aligned);
    }
    Aligner rollover;
    s = ideal(0xffffff00); assert(!rollover.update(s).aligned);
    s.timestampMs = uint32_t(0xffffff00u + 500u); assert(rollover.update(s).aligned);
    std::puts("Alignment AWP: Solo AWP start pose, front ignored, tolerances, wrapped heading and stable green PASS");
}
