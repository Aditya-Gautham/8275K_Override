#include <cassert>
#include "robot/setup_alignment.hpp"

int main() {
    setup_alignment::Reference reference;
    assert(!reference.shouldCapture(false));
    assert(!reference.valid(false) && !reference.lost());
    assert(reference.shouldCapture(true));
    reference.captured();
    assert(reference.valid(true) && !reference.shouldCapture(true));
    assert(reference.valid(true)); // Driver re-entry must not re-zero a pushed-in pose.
    assert(!reference.valid(false) && reference.lost());
    assert(!reference.valid(true) && !reference.shouldCapture(true));

    setup_recorder::Aligner aligner;
    setup_recorder::Snapshot snapshot;
    snapshot.x=-6.55; snapshot.y=-14; snapshot.heading=139.32;
    snapshot.poseValid=true; snapshot.ranges[0]={158,true,true};
    // Other sensors remain disconnected; only the front sensor is required.
    assert(aligner.update(snapshot).allInRange && !aligner.update(snapshot).aligned);
    snapshot.timestampMs=499; assert(!aligner.update(snapshot).aligned);
    snapshot.timestampMs=500; assert(aligner.update(snapshot).aligned);
    aligner = setup_recorder::Aligner{}; // Normal driver re-entry clears the stable window only.
    snapshot.timestampMs=10000; assert(!aligner.update(snapshot).aligned);
    snapshot.timestampMs=10499; assert(!aligner.update(snapshot).aligned);
    snapshot.timestampMs=10500; assert(aligner.update(snapshot).aligned);
    snapshot.poseValid=false; assert(!aligner.update(snapshot).aligned);
    snapshot.poseValid=true; snapshot.ranges[0].connected=false;
    assert(!aligner.update(snapshot).allInRange);
}
