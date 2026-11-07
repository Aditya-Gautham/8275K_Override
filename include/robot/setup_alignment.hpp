#pragma once

// Reuse the R5 setup branch's exact evaluator/targets, not a second odometry loop.
#include "../../tools/auton_setup_recorder/include/alignment.hpp"

namespace setup_alignment {
// A reference is captured once per program, at the first healthy driver tick.
// If tracking subsequently fails, require restart at the reference; do not turn
// green on a potentially corrupted pose after reconnecting a sensor.
class Reference {
    bool captured_ = false, lost_ = false;
public:
    bool shouldCapture(bool healthy) const { return healthy && !captured_; }
    void captured() { captured_ = true; }
    bool valid(bool healthy) {
        if (captured_ && !healthy) lost_ = true;
        return captured_ && !lost_ && healthy;
    }
    bool lost() const { return lost_; }
};
} // namespace setup_alignment
