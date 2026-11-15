#pragma once
#include <array>
#include <cmath>
#include <cstdint>
#include "recorder.hpp"

namespace setup_recorder {
// Target = the Solo AWP startPose() in src/autons.cpp (same route frame as the
// reference). frontMm is NaN: no front distance has been recorded for this
// setup, so that row is ignored. Record one and put it here to add the check.
struct AlignmentTarget {
    double x = 7.8, y = -14.5, heading = 215;
    double frontMm = unknown;
};
struct AlignmentTolerance {
    double positionIn = 0.25, headingDeg = 0.5, distanceMm = 10; // tightened for JIA_setup
    uint32_t stableMs = 500;
};
inline constexpr AlignmentTarget alignmentTarget {};
inline constexpr AlignmentTolerance alignmentTolerance {};
struct AlignmentCheck {
    double current, target, error, tolerance;
    bool within;
};
struct AlignmentState {
    std::array<AlignmentCheck, 4> checks {}; // X, Y, heading, FRONT. All other ranges are ignored.
    bool allInRange = false, aligned = false;
    uint32_t alignedAtMs = 0;
};
class Aligner {
  public:
    explicit Aligner(AlignmentTarget target = {}, AlignmentTolerance tolerance = {})
        : target_(target), tolerance_(tolerance) {}
    const AlignmentState& update(const Snapshot& s) {
        auto check = [](double value, double target, double tolerance, bool usable, bool angle = false) {
            const double error = angle ? std::remainder(value - target, 360.0) : value - target;
            return AlignmentCheck {value, target, error, tolerance,
                                   usable && std::isfinite(error) && std::fabs(error) <= tolerance};
        };
        auto rangeUsable = [](const Range& r) { return r.connected && r.valid && r.mm >= 20 && r.mm <= 2000; };
        const bool frontIgnored = !std::isfinite(target_.frontMm); // no recorded front distance
        state_.checks = {{check(s.x, target_.x, tolerance_.positionIn, s.poseValid),
                          check(s.y, target_.y, tolerance_.positionIn, s.poseValid),
                          check(s.heading, target_.heading, tolerance_.headingDeg, s.poseValid, true),
                          frontIgnored ? AlignmentCheck {unknown, target_.frontMm, unknown, tolerance_.distanceMm, true}
                                       : check(s.ranges[0].mm, target_.frontMm, tolerance_.distanceMm, rangeUsable(s.ranges[0]))}};
        state_.allInRange = true;
        for (const auto& c : state_.checks) state_.allInRange &= c.within;
        if (!state_.allInRange) { timing_ = false; state_.aligned = false; }
        else {
            if (!timing_) { timing_ = true; inRangeSince_ = s.timestampMs; }
            if (!state_.aligned && uint32_t(s.timestampMs - inRangeSince_) >= tolerance_.stableMs) {
                state_.aligned = true;
                state_.alignedAtMs = s.timestampMs;
            }
        }
        return state_;
    }
  private:
    AlignmentTarget target_;
    AlignmentTolerance tolerance_;
    AlignmentState state_;
    bool timing_ = false;
    uint32_t inRangeSince_ = 0;
};
} // namespace setup_recorder
