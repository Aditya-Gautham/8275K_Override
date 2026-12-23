"""Program/UI identification is not the Brain's Smart Field Control identity."""
import json
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]


class ProgramIdentityTests(unittest.TestCase):
    def test_download_name_and_slot(self):
        settings = json.loads((ROOT / "project.pros").read_text())["py/state"]
        self.assertEqual(settings["project_name"], "Prog Skills")
        self.assertEqual(settings["upload_options"]["slot"], 1)
        self.assertEqual(settings["upload_options"]["after"], "screen")
        config = (ROOT / "include/robot/competition.hpp").read_text()
        self.assertIn('COMP_AUTON = "Prog Skills";', config)

    def test_team_number_on_auton_selector(self):
        ui = (ROOT / "src/robot/screen_ui.cpp").read_text()
        select = ui.split("void drawSelect() {", 1)[1].split("void touchSelect(", 1)[0]
        self.assertRegex(select, r'label\([^;]*, "8275K"\);')
        self.assertNotIn("3177B", ui)


if __name__ == "__main__":
    unittest.main()
