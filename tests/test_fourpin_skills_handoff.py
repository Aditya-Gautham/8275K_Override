"""Host-only Four Pin -> Skills handoff; no robot or physical accuracy claims."""
from pathlib import Path
import re
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


def active_source(text):
    return re.sub(r"/\*.*?\*/|//[^\n]*", "", text, flags=re.S)


def function(source, signature):
    """Extract a complete function from comment-free source by brace depth."""
    source = active_source(source)
    start = source.index(signature)
    opening = source.index("{", start)
    depth = 1
    end = opening + 1
    while depth:
        if source[end] == "{":
            depth += 1
        elif source[end] == "}":
            depth -= 1
        end += 1
    return source[start:end]


class FourPinSkillsHandoffTests(unittest.TestCase):
    def test_actual_handoff_source_with_live_pose_and_cancellation(self):
        source = (ROOT / "src/autons.cpp").read_text()
        helper = function(source, "bool runFourPinSkillsOpener()")
        harness = r'''
#include <cassert>
#include <string>
#include <vector>
struct Pose { double x, y, heading; };
Pose livePose{0, 0, 0};
bool enabled = true, finishOk = true, disableAfterWait = false;
bool asynchronous = false, pending = false;
int fourPinCalls = 0;
std::vector<std::string> events;
namespace motiontest {
bool allowed() { return enabled; }
void asyncMotions(bool value) {
    events.emplace_back(value ? "async" : "sync");
    asynchronous = value;
}
bool waitForScriptMotions() {
    events.emplace_back("wait");
    assert(pending); // The opener's last move can still be in flight.
    // An intentionally imperfect measured endpoint, not the nominal (27, 0).
    livePose = {26.7, 0.3, 317.5};
    pending = false;
    if (disableAfterWait) enabled = false;
    return finishOk && enabled;
}
}
void fourPinStack() {
    events.emplace_back("four-pin");
    ++fourPinCalls;
    motiontest::asyncMotions(true);
    livePose = {25, 1, 310};
    pending = true;
}
''' + helper + r'''
void reset() {
    enabled = finishOk = true;
    disableAfterWait = asynchronous = pending = false;
    fourPinCalls = 0;
    events.clear();
    livePose = {0, 0, 0};
}
int main() {
    reset();
    enabled = false;
    assert(!runFourPinSkillsOpener());
    assert(fourPinCalls == 0 && events.empty());

    reset();
    assert(runFourPinSkillsOpener());
    assert(fourPinCalls == 1 && !pending && !asynchronous);
    assert((events == std::vector<std::string>{"four-pin", "async", "wait", "sync"}));
    assert(livePose.x == 26.7 && livePose.y == 0.3 && livePose.heading == 317.5);

    reset();
    finishOk = false;
    assert(!runFourPinSkillsOpener());
    assert(!asynchronous && events.back() == "sync");

    reset();
    disableAfterWait = true;
    assert(!runFourPinSkillsOpener());
    assert(!asynchronous && events.back() == "sync");
}
'''
        with tempfile.TemporaryDirectory(prefix="8275k-fourpin-handoff-") as directory:
            cpp = Path(directory) / "handoff.cpp"
            exe = Path(directory) / "handoff"
            cpp.write_text(harness)
            subprocess.run([
                "clang++", "-std=c++20", "-Wall", "-Wextra", "-Werror",
                "-fsanitize=address,undefined", str(cpp), "-o", str(exe),
            ], check=True)
            subprocess.run([str(exe)], check=True)

    def test_skills_starts_with_handoff_not_nominal_pose_reset(self):
        source = (ROOT / "src/autons.cpp").read_text()
        skills = function(source, "void progSkills()")
        body = skills.split("{", 1)[1].lstrip()
        self.assertTrue(body.startswith("if (!runFourPinSkillsOpener()) return;"))
        self.assertNotIn("startPose(", skills)
        self.assertNotIn("setPose(", skills)
        self.assertNotIn("syncToPods(", skills)
        self.assertNotIn("asyncMotions(true)", skills)
        # The handoff must precede Skills driving; the route author controls
        # claw/lift timing, including whether to open the claw at this boundary.
        self.assertLess(skills.index("runFourPinSkillsOpener()"),
                        skills.index("chassis.moveToPoint("))
        # The helper is a route function, not another run submission/callback.
        helper = function(source, "bool runFourPinSkillsOpener()")
        for forbidden in ("runRoutine(", "runAuton(", "startPose(", "setPose(",
                          "syncToPods(", "superstructure.cascade().stop("):
            self.assertNotIn(forbidden, helper)
        self.assertEqual(helper.count("fourPinStack();"), 1)
        self.assertNotIn("runFourPinSkillsOpener(", (ROOT / "src/main.cpp").read_text())

    def test_standalone_opener_and_combined_motion_capacity(self):
        source = (ROOT / "src/autons.cpp").read_text()
        four_pin = function(source, "void fourPinStack()")
        skills = function(source, "void progSkills()")
        self.assertIn("motiontest::asyncMotions(true);", four_pin)
        self.assertIn("startPose(7.8, -14.5, 215);", four_pin)
        self.assertIn("distanceOdom.syncToPods();", four_pin)
        self.assertNotIn("runFourPinSkillsOpener(", four_pin)
        self.assertNotIn("progSkills(", four_pin)
        motions = r"chassis\.(?:moveToPoint|moveToPose|turnToPoint|turnToHeading|swingToPoint|swingToHeading|driveStraight|follow)\("
        opener_count = len(re.findall(motions, four_pin))
        skills_count = len(re.findall(motions, skills))
        capacity = int(re.search(r"maxSteps\s*=\s*(\d+)",
                                (ROOT / "include/robot/motion_config.hpp").read_text()).group(1))
        self.assertGreater(opener_count, 0)
        self.assertGreater(skills_count, 0)
        self.assertLessEqual(opener_count + skills_count, capacity)
        registry = source.split("const AutonRoutine AUTON_LIST[] = {", 1)[1].split("};", 1)[0]
        self.assertRegex(registry, r'\{"Four Pin",\s*fourPinStack(?:,\s*true)?\}')
        self.assertIn("bool worker = true;", (ROOT / "include/autons.h").read_text())


if __name__ == "__main__":
    unittest.main()
