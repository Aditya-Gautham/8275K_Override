#include <cassert>
#include <cmath>
#include <cstdio>
#include "guide.hpp"
using namespace setup_recorder;
static bool near(double a, double b) { return std::fabs(a - b) < 1e-6; }
int main() {
    // target = the routine's start pose, front row ignored
    const auto t = targetFor(auton_starts::LIST[1]);
    assert(t.x == 5 && t.y == -14.5 && t.heading == 180 && !std::isfinite(t.frontMm));
    Snapshot s; s.x = 5; s.y = -14.5; s.heading = 180; s.poseValid = true; // front disconnected
    Aligner a(t); assert(a.update(s).allInRange && a.update(s).checks[3].within);
    s.timestampMs = 500; assert(a.update(s).aligned);
    s.x = 5.6; assert(!a.update(s).allInRange);

    // guidance is robot-relative: forward along the nose, right along the robot's right
    AlignmentTarget tg; tg.x = 0; tg.y = 5; tg.heading = 0;
    auto g = guidance(0, 0, 0, tg); assert(g.valid && near(g.forwardIn, 5) && near(g.rightIn, 0) && near(g.turnCwDeg, 0));
    tg.x = 3; tg.y = 0; g = guidance(0, 0, 0, tg); assert(near(g.forwardIn, 0) && near(g.rightIn, 3));
    tg.x = 5; tg.y = 0; g = guidance(0, 0, 90, tg); assert(near(g.forwardIn, 5) && near(g.rightIn, 0)); // facing +X
    tg.x = 0; tg.y = -5; g = guidance(0, 0, 90, tg); assert(near(g.forwardIn, 0) && near(g.rightIn, 5));
    tg.x = 0; tg.y = -5; g = guidance(0, 0, 180, tg); assert(near(g.forwardIn, 5) && near(g.rightIn, 0)); // facing -Y
    tg.x = -3; tg.y = 0; g = guidance(0, 0, 180, tg); assert(near(g.forwardIn, 0) && near(g.rightIn, 3));
    tg.x = 0; tg.y = 0; tg.heading = 10; g = guidance(0, 0, 350, tg); assert(near(g.turnCwDeg, 20));
    tg.heading = 350; g = guidance(0, 0, 10, tg); assert(near(g.turnCwDeg, -20));
    assert(!guidance(NAN, 0, 0, tg).valid && !guidance(0, 0, NAN, tg).valid);

    // session flow: select only on the list, START from either phase, RESELECT goes back
    Session session; assert(session.phase() == Session::Phase::Select && session.selected() == 0);
    assert(!session.select(-1) && !session.select(auton_starts::COUNT) && session.selected() == 0);
    assert(session.select(1) && session.selected() == 1);
    const auto begun = session.begin();
    assert(session.phase() == Session::Phase::Align && begun.x == auton_starts::LIST[1].x && begun.heading == 180);
    assert(!session.select(0) && session.selected() == 1); // list is read-only while aligning
    session.reselect(); assert(session.phase() == Session::Phase::Select && session.select(2));
    assert(session.begin().heading == auton_starts::LIST[2].heading);
    std::puts("Guide: start-pose targets, robot-relative push/slide/turn, select/START/RESELECT PASS");
}
