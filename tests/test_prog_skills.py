"""Independent Skills routine/registration checks; no robot movement."""
from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[1]


class ProgSkillsTests(unittest.TestCase):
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
        self.assertIn('COMP_AUTON = "Elims Opener"', comp)
        self.assertIn("COMP_LOCK_AUTON", comp)
        self.assertEqual(entries[5], ("Elims Opener", "elims"))
        self.assertEqual(entries[13], ("Prog Skills", "progSkills"))
        main = (ROOT / "src/main.cpp").read_text()
        self.assertNotIn("progSkills(", main)


if __name__ == "__main__":
    unittest.main()
