"""Program/UI identification is not the Brain's Smart Field Control identity."""
import json
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]


class ProgramIdentityTests(unittest.TestCase):
    def test_download_name_and_slot(self):
        settings = json.loads((ROOT / "project.pros").read_text())["py/state"]
        self.assertEqual(settings["project_name"], "8275K Elims")
        self.assertEqual(settings["upload_options"]["description"], "8275K Elims")
        self.assertEqual(settings["upload_options"]["slot"], 1)
        self.assertEqual(settings["upload_options"]["after"], "screen")

    def test_read_only_team_labels(self):
        ui = (ROOT / "src/robot/screen_ui.cpp").read_text()
        self.assertIn('COL_DIM, "8275K");', ui)
        self.assertIn('"8275K | Claw H cmd: %s (B)"', ui)
        self.assertNotIn("3177B", ui)


if __name__ == "__main__":
    unittest.main()
