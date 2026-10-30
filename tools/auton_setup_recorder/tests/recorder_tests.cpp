#include <cassert>
#include <cmath>
#include <cstdio>
#include "recorder.hpp"
#include "robot/config.hpp"
#include "pros/error.h"
using namespace setup_recorder;

// ACTUAL_CSV_IMPLEMENTATION

int main(int argc, char**) {
    Snapshot live;
    live.timestampMs = 1234;
    live.x = -8.25; live.y = -12; live.heading = 195;
    live.poseValid = true;
    live.imuStartRaw = 1; live.imuRaw = 16;
    live.verticalDegrees = 1080; live.horizontalDegrees = -720;
    live.ranges = {{{500, true, true}, {0, true, false}, {0, false, false}, {250, true, true}}};
    if (argc > 1) { printCsv(live); return 0; }
    assert(live.dx() == -2 && live.dy() == 4 && live.dHeading() == 15);
    Capture c;
    assert(!c.captured());
    c.record(live); // No readiness flag or prior release required.
    assert(c.captured() && c.saved().x == -8.25);
    live.x = 100;
    live.ranges[0].mm = 900;
    c.record(live);
    assert(c.saved().x == -8.25 && c.saved().ranges[0].mm == 500); // Frozen deep copy.
    Capture invalid;
    live.poseValid = false;
    live.heading = 550; // Continuous heading changes must not wrap.
    invalid.record(live);
    assert(!invalid.saved().poseValid && invalid.saved().dHeading() == 370);
    assert(!invalid.saved().ranges[1].valid && invalid.saved().ranges[1].connected);
    assert(!invalid.saved().ranges[2].connected);
    Capture restarted;
    assert(!restarted.captured());
    std::puts("Recorder: immediate one-shot capture, reference deltas and frozen raw values PASS");
}
