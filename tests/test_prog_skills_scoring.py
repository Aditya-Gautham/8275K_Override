"""The old pneumatic scoring sequence is not wired into the rebuilt robot."""
from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[1]


class ProgSkillsScoringTests(unittest.TestCase):
    def setUp(self):
        self.source = (ROOT / "src/autons.cpp").read_text()
        active = re.sub(r"/\*.*?\*/|//[^\n]*", "", self.source, flags=re.S)
        self.skills = active.split("void progSkills() {", 1)[1].split("void turn135()", 1)[0]

    def test_no_legacy_release_or_new_claw_commands_in_routes(self):
        for symbol in ("manualClaw", "togglePistons", "startLowerToBottom",
                       "openClawBelowIn", "waitForClawRelease", "ratchetClaw"):
            with self.subTest(symbol=symbol):
                self.assertNotRegex(self.source, rf"\b{symbol}\b")

    def test_opener_and_independent_lift_moves_are_retained(self):
        self.assertIn("if (!runFourPinSkillsOpener()) return;", self.skills)
        self.assertIn("moveToHeight(3)", self.skills)
        self.assertIn("moveToHeight(32.5)", self.skills)
        self.assertIn("moveToHeight(34.5)", self.skills)


if __name__ == "__main__":
    unittest.main()
