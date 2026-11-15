"""Non-actuating host tests plus built-firmware isolation checks."""
from pathlib import Path
import csv
import io
import json
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
TEAM = ROOT.parents[1]


class AwpAlignerTests(unittest.TestCase):
    def test_project_and_no_control_paths(self):
        project = json.loads((ROOT / "project.pros").read_text())["py/state"]
        team = json.loads((TEAM / "project.pros").read_text())["py/state"]
        enoch = json.loads((TEAM / "tools/auton_setup_recorder/project.pros").read_text())["py/state"]
        self.assertEqual(project["project_name"], "JIA_setup")
        self.assertEqual(project["upload_options"]["slot"], 1)
        self.assertNotEqual(project["upload_options"]["slot"], team["upload_options"]["slot"])
        self.assertNotEqual(project["upload_options"]["slot"], enoch["upload_options"]["slot"])
        main = (ROOT / "src/main.cpp").read_text()
        for forbidden in ("move_voltage", "setBrakeMode", "DigitalOut", "runRoutine(", "chassis.calibrate",
                          "imu.reset(", "is_calibrating()", "cfg::DS_LEFT", "cfg::DS_RIGHT"):
            self.assertNotIn(forbidden, main)
        for callback in ("disabled", "competition_initialize", "autonomous", "opcontrol"):
            self.assertIn(f'extern "C" void {callback}() {{}}', main)
        self.assertIn("lemlib::update(); // Prime", main)
        self.assertIn("aligner.update(s)", main)
        self.assertIn("JIA_setup - SOLO AWP ALIGNER (slot 1)", main)
        self.assertIn("positionIn = 0.25, headingDeg = 0.5", (ROOT / "include/alignment.hpp").read_text())

    def test_reference_and_target_match_solo_awp(self):
        recorder = (ROOT / "include/recorder.hpp").read_text()
        self.assertIn("referenceX = 6.25, referenceY = -16, referenceHeading = 180", recorder)
        alignment = (ROOT / "include/alignment.hpp").read_text()
        self.assertIn("double x = 7.8, y = -14.5, heading = 215;", alignment)
        self.assertIn("double frontMm = unknown;", alignment)
        routes = (TEAM / "src/autons.cpp").read_text()
        body = routes.split("void soloAWP() {", 1)[1].split("\n}\n", 1)[0]
        self.assertIn("startPose(7.8, -14.5, 215);", body) # target must stay the Solo AWP start pose

    def test_alignment_tolerances_and_stability(self):
        with tempfile.TemporaryDirectory(prefix="8275k-awp-align-test-") as tmp:
            binary = str(Path(tmp) / "test")
            subprocess.run(["clang++", "-std=c++20", "-Wall", "-Wextra", "-Werror",
                            "-I", str(ROOT / "include"), str(ROOT / "tests/alignment_tests.cpp"),
                            "-o", binary], check=True)
            subprocess.run([binary], check=True)


if __name__ == "__main__":
    unittest.main()
