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

    def test_skills_chaining_starts_only_at_marker(self):
        source = (ROOT / "src/autons.cpp").read_text()
        before, skills = source.split("void progSkills() {", 1)
        skills, after = skills.split("\n// test / tuning routines", 1)
        self.assertNotIn("chainNextMotion", before + after)
        earlier, chained = skills.split("// MOTION CHAIN STARTING FROM HERE:", 1)
        self.assertNotIn("chainNextMotion", earlier)
        lines = chained.splitlines()
        motions = [i for i, line in enumerate(lines)
                   if re.search(r"chassis\.(moveToPoint|turnToPoint|turnToHeading)\(", line)]
        self.assertGreater(len(motions), 1)
        self.assertEqual(chained.count("motiontest::chainNextMotion();"), len(motions)-1)
        for i in motions[:-1]:
            self.assertIn("motiontest::chainNextMotion();", lines[i-1])
        # Final approach must stop before the scoring delay/claw release.
        self.assertNotIn("chainNextMotion", lines[motions[-1]-1])
        self.assertIn("pros::delay(500);", "\n".join(lines[motions[-1]+1:]))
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
        # The initial copy is intentionally allowed to diverge as Skills is tuned.
        self.assertIn("startPose(", skills)
        self.assertIn("chassis.moveToPoint(", skills)
        self.assertNotIn("soloAWP();", skills)

    def test_selector_worker_and_capacity(self):
        source = (ROOT / "src/autons.cpp").read_text()
        registry = source.split("const AutonRoutine AUTON_LIST[] = {", 1)[1].split("};", 1)[0]
        entries = re.findall(r'^\s*\{"([^"]+)",\s*(\w+)', registry, re.M)
        self.assertEqual(entries[-1], ("Prog Skills", "progSkills"))
        self.assertLessEqual(len(entries), 15)
        self.assertIn('{"Prog Skills", progSkills, true}', registry)
        self.assertIn("motiontest::runAuton(routine.name", source)
        self.assertIn("if (!robot::autonomousEnabled()) return;", source)
        header = (ROOT / "include/autons.h").read_text()
        self.assertIn("void progSkills();", header)
        self.assertIn("DEFAULT_AUTON_NAME = COMP_AUTON", header) # chosen by name in robot/competition.hpp
        comp = (ROOT / "include/robot/competition.hpp").read_text()
        self.assertIn('COMP_AUTON = "Solo AWP"', comp) # match default: Solo AWP
        self.assertIn("COMP_LOCK_AUTON", comp)
        self.assertEqual(entries[5], ("Elims Opener", "elims"))
        self.assertEqual(entries[13], ("Prog Skills", "progSkills"))
        main = (ROOT / "src/main.cpp").read_text()
        self.assertNotIn("progSkills(", main)


if __name__ == "__main__":
    unittest.main()
