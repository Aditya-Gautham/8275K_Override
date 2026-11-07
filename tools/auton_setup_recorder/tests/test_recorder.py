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


class RecorderTests(unittest.TestCase):
    def test_capture_and_actual_csv(self):
        main = (ROOT / "src/recorder_r4.cpp").read_text()
        csv_code = main.split("void printCsv(", 1)[1].split("\nvoid recorderTask", 1)[0]
        harness = (ROOT / "tests/recorder_tests.cpp").read_text().replace(
            "// ACTUAL_CSV_IMPLEMENTATION", "void printCsv(" + csv_code)
        with tempfile.TemporaryDirectory(prefix="8275k-setup-test-") as tmp:
            binary = str(Path(tmp) / "test")
            subprocess.run(["clang++", "-std=c++20", "-Wall", "-Wextra", "-Werror",
                            "-I", str(ROOT / "include"), "-I", str(TEAM / "include"),
                            "-x", "c++", "-", "-o", binary], input=harness, text=True, check=True)
            subprocess.run([binary], check=True)
            output = subprocess.run([binary, "csv"], check=True, capture_output=True, text=True).stdout
        rows = list(csv.DictReader(io.StringIO(output)))
        self.assertEqual(len(rows), 1)
        row = rows[0]
        self.assertNotIn(None, row) # No mismatched header/data field counts.
        self.assertEqual(row["record_type"], "SETUP_RECORD")
        self.assertEqual(float(row["ref_x_in"]), -6.25)
        self.assertEqual(float(row["ref_y_in"]), -16)
        self.assertEqual(float(row["ref_heading_deg"]), 180)
        self.assertEqual(float(row["dx_in"]), -2)
        self.assertEqual(float(row["dy_in"]), 4)
        self.assertEqual(float(row["dheading_deg"]), 15)
        self.assertEqual(row["front_mm"], "500")
        self.assertEqual(row["back_valid"], "0")
        self.assertEqual(row["left_mm"], "")
        self.assertEqual(row["left_connected"], "0")
        self.assertEqual(row["back_port"], "15")

    def test_project_and_no_control_paths(self):
        project = json.loads((ROOT / "project.pros").read_text())["py/state"]
        team = json.loads((TEAM / "project.pros").read_text())["py/state"]
        self.assertEqual(project["project_name"], "8275K Auton Setup")
        self.assertEqual(project["upload_options"]["slot"], 8)
        self.assertNotEqual(project["upload_options"]["slot"], team["upload_options"]["slot"])
        main = (ROOT / "src/main.cpp").read_text()
        for forbidden in ("move_voltage", "setBrakeMode", "DigitalOut", "runRoutine(", "chassis.calibrate"):
            self.assertNotIn(forbidden, main)
        for callback in ("disabled", "competition_initialize", "opcontrol"):
            self.assertIn(f'extern "C" void {callback}() {{}}', main)
        # a timed run / field autonomous only presses START; it never moves anything
        self.assertIn('extern "C" void autonomous() { startRequested.store(true); }', main)
        self.assertIn("aligner = Aligner(session.begin(), alignmentTolerance);", main)
        self.assertIn("lemlib::setPose(lemlib::Pose(referenceX, referenceY, referenceHeading));", main)
        self.assertIn('#include "guide.hpp"', main)
        self.assertIn("lemlib::update(); // Prime", main)
        self.assertNotIn("prepareSensors", main)
        self.assertNotIn("imu.reset(", main)
        self.assertNotIn("PLEASE WAIT", main)
        self.assertNotIn("NOT READY", main)
        self.assertNotIn("imu.reset(", main)
        self.assertNotIn("is_calibrating()", main)
        self.assertNotIn('"INVALID"', main)
        self.assertNotIn('"MISSING"', main)
        self.assertNotIn("back(backDistancePort)", main)
        self.assertNotIn("read(back)", main)
        self.assertNotIn("Back P15", main)
        self.assertNotIn("cfg::DS_LEFT", main)
        self.assertNotIn("cfg::DS_RIGHT", main)
        self.assertNotIn("trackingLost", main)
        self.assertNotIn("is_calibrating()", main)
        self.assertNotIn("imu.is_installed()", main)
        self.assertIn("ALIGNER R5", main)
        self.assertIn("aligner.update(s)", main)
        self.assertIn("$(SRCDIR)/recorder_r4.cpp", (ROOT / "Makefile").read_text())

    def test_alignment_tolerances_and_stability(self):
        for source in ("tests/alignment_tests.cpp", "tests/guide_tests.cpp"):
            with tempfile.TemporaryDirectory(prefix="8275k-align-test-") as tmp:
                binary = str(Path(tmp) / "test")
                subprocess.run(["clang++", "-std=c++20", "-Wall", "-Wextra", "-Werror",
                                "-I", str(ROOT / "include"), "-I", str(TEAM / "include"),
                                str(ROOT / source), "-o", binary], check=True)
                subprocess.run([binary], check=True)

    def test_linked_firmware_is_sensor_only(self):
        elf = ROOT / "bin/monolith.elf"
        self.assertTrue(elf.exists(), "Build the recorder before checking isolation")
        symbols = subprocess.run(["arm-none-eabi-nm", "-C", str(elf)], check=True,
                                 capture_output=True, text=True).stdout
        for expected in ("lemlib::update()", "lemlib::setPose", " initialize", " autonomous", " opcontrol"):
            self.assertIn(expected, symbols)
        for forbidden in ("lemlib::Chassis::", "TogglePistons", "subsystems::Claw", "cascade_bringup::",
                          "Motor::Motor(", "MotorGroup::MotorGroup("):
            self.assertNotIn(forbidden, symbols)


if __name__ == "__main__":
    unittest.main()
