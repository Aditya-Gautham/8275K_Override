"""Scope checks for the opt-in scoring descent, without running the robot."""
from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[1]


class ProgSkillsScoringTests(unittest.TestCase):
    def setUp(self):
        self.source = (ROOT / "src/autons.cpp").read_text()
        self.before, route = self.source.split("void progSkills() {", 1)
        self.route, self.after = route.split("\n// test / tuning routines", 1)
        self.active = re.sub(r"/\*.*?\*/|//[^\n]*", "", self.route, flags=re.S)

    def test_seven_explicit_release_heights(self):
        heights = re.findall(
            r"startLowerToBottom\(10000,\s*\{\.openClawBelowIn\s*=\s*([\d.]+)\}\)",
            self.active,
        )
        self.assertEqual([float(h) for h in heights], [26.5, 4.5, 10, 15.5, 22, 28.5, 4.5])
        self.assertEqual(self.active.count("waitForClawRelease()"), 7)

    def test_no_global_claw_interlock_or_other_auton_opt_in(self):
        self.assertNotIn("startLowerToBottom(", self.before + self.after)
        main = (ROOT / "src/main.cpp").read_text()
        self.assertNotIn("startLowerToBottom(", main)
        # Pickup/ordinary height requests stay explicit and separate.
        self.assertIn("startMoveToHeight(3)", self.active)
        self.assertIn("startMoveToHeight(4)", self.active)
        self.assertEqual(self.active.count("manualClaw.close()"), 7)

    def test_height_condition_replaces_fixed_scoring_waits(self):
        self.assertNotIn("pros::delay(500)", self.active)
        self.assertNotIn("pros::delay(750)", self.active)
        # Retain initial opening and the existing matchloader delays.
        self.assertEqual(self.active.count("manualClaw.open()"), 1)
        self.assertEqual(self.active.count("pros::delay(150)"), 7)
        self.assertEqual(self.active.count("waitAuton(200)"), 7)

    def test_final_bottom_wait_and_cycle_one_raise_retained(self):
        self.assertRegex(self.active, r"waitForClawRelease\(\);\s*cascade_bringup::waitForHeight\(\);")
        self.assertEqual(self.active.count("waitForHeight()"), 1)
        self.assertIn("startMoveToHeight(11)", self.active)
        self.assertIn("chassis.driveStraight(6, 700", self.active)


if __name__ == "__main__":
    unittest.main()
