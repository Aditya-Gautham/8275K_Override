#pragma once
#include <cmath>
#include "alignment.hpp"
#include "robot/auton_starts.hpp"

// Selector + "move this way" guidance for the slot-8 aligner. Pure logic, no
// PROS calls, so the host tests cover it (tests/guide_tests.cpp).
namespace setup_recorder {

/** Alignment target for a routine: its start pose, no front-distance row. */
inline AlignmentTarget targetFor(const auton_starts::Start& start) {
    AlignmentTarget t;
    t.x = start.x; t.y = start.y; t.heading = start.heading;
    t.frontMm = unknown; // ignored by Aligner
    return t;
}

/** How far to push the robot, in its own frame, to reach the target.
 * forwardIn > 0: push toward the robot's nose; rightIn > 0: toward its right
 * side; turnCwDeg > 0: rotate clockwise (seen from above). */
struct Guidance {
    double forwardIn = 0, rightIn = 0, turnCwDeg = 0;
    bool valid = false;
};
inline Guidance guidance(double x, double y, double headingDeg, const AlignmentTarget& target) {
    Guidance g;
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(headingDeg)) return g;
    const double ex = target.x - x, ey = target.y - y;
    const double h = headingDeg * M_PI / 180.0; // 0 = +Y, CW positive
    // robot forward = (sin h, cos h); robot right = (cos h, -sin h)
    g.forwardIn = ex * std::sin(h) + ey * std::cos(h);
    g.rightIn = ex * std::cos(h) - ey * std::sin(h);
    g.turnCwDeg = std::remainder(target.heading - headingDeg, 360.0);
    g.valid = true;
    return g;
}

/** Screen flow: pick a routine, press START at the reference spot, then align. */
class Session {
  public:
    enum class Phase { Select, Align };
    Phase phase() const { return phase_; }
    int selected() const { return selected_; }
    const auton_starts::Start& start() const { return auton_starts::LIST[selected_]; }
    bool select(int index) {
        if (phase_ != Phase::Select || index < 0 || index >= auton_starts::COUNT) return false;
        selected_ = index;
        return true;
    }
    /** START pressed (or autonomous() fired): the caller seeds the reference
     * pose and builds the Aligner from target(). Allowed from either phase so
     * a second press re-seeds after the robot is put back on the reference. */
    AlignmentTarget begin() {
        phase_ = Phase::Align;
        return targetFor(start());
    }
    void reselect() { phase_ = Phase::Select; }
  private:
    Phase phase_ = Phase::Select;
    int selected_ = 0;
};
} // namespace setup_recorder
