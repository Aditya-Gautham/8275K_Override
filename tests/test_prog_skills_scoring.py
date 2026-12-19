"""The old pneumatic scoring sequence is not wired into the rebuilt robot."""
from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[1]


class ProgSkillsScoringTests(unittest.TestCase):
    def setUp(self):
        source = (ROOT / "src/autons.cpp").read_text()
        active = re.sub(r"/\*.*?\*/|//[^\n]*", "", source, flags=re.S)
        self.skills = active.split("void progSkills() {", 1)[1].split("void turn135()", 1)[0]

    def test_no_legacy_pneumatic_release_in_routes(self):
        for symbol in ("manualClaw", "togglePistons", "startLowerToBottom",
                       "openClawBelowIn", "waitForClawRelease", "ratchetClaw"):
            with self.subTest(symbol=symbol):
                self.assertNotRegex(self.skills, rf"\b{symbol}\b")

    def test_matchloads_and_scoring_use_current_subsystems(self):
        self.assertEqual(self.skills.count("superstructure.claw().intake();"), 6)
        self.assertEqual(re.findall(r"moveToHeight\(([\d.]+)\)", self.skills),
                         ["34.5", "14", "20", "25.5", "32", "38.5"])
        self.assertEqual(len(re.findall(r"returnToBottom\(\);\s*superstructure\.claw\(\)\.outtake\(\);",
                                        self.skills)), 6)


if __name__ == "__main__":
    unittest.main()
