"""Five-pin Skills uses the motorized claw and staged lift moves."""
from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[1]


class ProgSkillsScoringTests(unittest.TestCase):
    def setUp(self):
        self.source = (ROOT / "src/autons.cpp").read_text()
        active = re.sub(r"/\*.*?\*/|//[^\n]*", "", self.source, flags=re.S)
        self.skills = active.split("void progSkills() {", 1)[1].split("void turn135()", 1)[0]

    def test_no_legacy_release_in_skills(self):
        for symbol in ("manualClaw", "togglePistons", "startLowerToBottom",
                       "openClawBelowIn", "waitForClawRelease", "ratchetClaw"):
            with self.subTest(symbol=symbol):
                self.assertNotRegex(self.skills, rf"\b{symbol}\b")

    def test_five_scores_and_lift_targets(self):
        self.assertEqual(self.skills.count("claw.open();"), 6)  # Also opens before one pickup.
        self.assertEqual(self.skills.count("claw.close({.liftAssist = false});"), 2)
        self.assertIn("cascade.moveToHeight(32);", self.skills)
        self.assertIn("cascade.moveToHeight(38.5);", self.skills)
        self.assertEqual(self.skills.count("cascade.returnToBottom6V();"), 2)


if __name__ == "__main__":
    unittest.main()
