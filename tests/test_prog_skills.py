"""Independent Skills routine/registration checks; no robot movement."""
from pathlib import Path
import re
import unittest
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]


class ProgSkillsTests(unittest.TestCase):
    def test_chaining_policy_and_deadline(self):
        with tempfile.TemporaryDirectory() as directory:
            exe = Path(directory) / "chaining"
            subprocess.run(["clang++", "-std=c++20", "-Wall", "-Wextra", "-Werror",
                            "-I", str(ROOT / "include"), str(ROOT / "tests/motion_chaining_tests.cpp"),
                            "-o", str(exe)], check=True)
            subprocess.run([str(exe)], check=True)

    def test_active_skills_is_unchained_and_worker_api_remains_available(self):
        source = (ROOT / "src/autons.cpp").read_text()
        skills = source.split("void progSkills() {", 1)[1].split(
            "\n// test / tuning routines", 1)[0]
        # The experimental chained tail is retained as a block comment, not run.
        active = re.sub(r"/\*.*?\*/|//[^\n]*", "", skills, flags=re.S)
        self.assertNotIn("chainNextMotion", active)
        motions = re.findall(r"chassis\.(moveToPoint|turnToPoint|turnToHeading)\(", active)
        self.assertGreater(len(motions), 1)
        self.assertIn("motiontest::asyncMotions(true);", active)
        self.assertIn("chassis.waitUntilDone();", active)
        self.assertIn("claw.open();", active)
        # Keep the optional worker chaining contract covered independently.
        runner = (ROOT / "src/robot/motion_runner.cpp").read_text()
        self.assertIn("request.chainToNext = chainNext;", runner)
        self.assertIn("chainNext = false; // Consumed", runner)
        self.assertIn("chainHandoff.expired(pros::millis())", runner)
        self.assertIn("chainHandoff.clear(); // The next controller", runner)
        self.assertIn("if (directScriptCall() && allowed()) chainNext = true;", runner)
        self.assertIn("if (allowed() && job.routine && executingRequest)", runner)

    def test_skills_is_independent_and_editable_from_awp(self):
        source = (ROOT / "src/autons.cpp").read_text()
        skills = source.split("void progSkills() {", 1)[1].split(
            "\n// test / tuning routines", 1)[0].strip()
        self.assertEqual(skills.count("startPose("), 1)
        self.assertIn("startPose(5.625, -15.5, 180);", skills)
        self.assertIn("distanceOdom.syncToPods();", skills)
        active = re.sub(r"/\*.*?\*/|//[^\n]*", "", skills, flags=re.S)
        self.assertNotIn("runFourPinSkillsOpener(", active)
        self.assertIn("chassis.moveToPoint(", skills)
        self.assertNotIn("soloAWP();", skills)

    def test_selector_worker_and_capacity(self):
        source = (ROOT / "src/autons.cpp").read_text()
        registry = source.split("const AutonRoutine AUTON_LIST[] = {", 1)[1].split("};", 1)[0]
        entries = re.findall(r'^\s*\{"([^"]+)",\s*(\w+)', registry, re.M)
        self.assertIn(("Prog Skills", "progSkills"), entries) # routes may be appended after it (Four Pin)
        self.assertEqual(len({name for name, _ in entries}), len(entries))
        self.assertIn('{"Prog Skills", progSkills, true}', registry)
        self.assertIn("motiontest::runAuton(routine.name", source)
        self.assertIn("if (!robot::autonomousEnabled()) return;", source)
        header = (ROOT / "include/autons.h").read_text()
        self.assertIn("void progSkills();", header)
        self.assertIn("DEFAULT_AUTON_NAME = COMP_AUTON", header) # chosen by name in robot/competition.hpp
        comp = (ROOT / "include/robot/competition.hpp").read_text()
        self.assertIn('COMP_AUTON = "Prog Skills"', comp) # current test default
        self.assertIn("COMP_LOCK_AUTON", comp)
        self.assertEqual(entries[5], ("Elims Opener", "elims"))
        self.assertEqual(entries[13], ("Prog Skills", "progSkills"))
        main = (ROOT / "src/main.cpp").read_text()
        self.assertNotIn("progSkills(", main)


if __name__ == "__main__":
    unittest.main()
