#include <cassert>
#include <cstdint>
#include <initializer_list>
#include "robot/motion_chaining.hpp"

int main() {
    using namespace motiontest;
    for (Kind kind : {Kind::Point, Kind::Turn, Kind::Swing, Kind::Pose}) {
        for (bool optIn : {false, true}) {
            for (float minSpeed : {0.f, 20.f}) {
                for (int i=0; i<=static_cast<int>(Exit::Skipped); ++i) {
                    MotionRequest r; r.kind=kind; r.chainToNext=optIn; r.minSpeed=minSpeed;
                    const auto exit=static_cast<Exit>(i);
                    assert(chainingExit(r,exit)==(optIn && minSpeed>0 && exit==Exit::EarlyExit &&
                           (kind==Kind::Point || kind==Kind::Turn)));
                }
            }
        }
    }
    ChainHandoff handoff;
    assert(!handoff.expired(10000));
    handoff.retain(100);
    assert(!handoff.expired(149));
    handoff.retain(149); // Repeated cleanup must not grant another 50 ms.
    assert(handoff.expired(150));
    handoff.clear(); assert(!handoff.expired(10000));
    handoff.retain(UINT32_MAX-20);
    assert(!handoff.expired(28)); assert(handoff.expired(29));
}
