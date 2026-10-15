"""Host math plus shadow-only integration contracts; no robot is simulated."""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class SkillsEkfTests(unittest.TestCase):
    def test_math(self):
        with tempfile.TemporaryDirectory(prefix="8275k-ekf-test-") as directory:
            executable = Path(directory) / "ekf-test"
            subprocess.run([
                "clang++", "-std=c++20", "-Wall", "-Wextra", "-Werror",
                "-fsanitize=address,undefined", "-g", "-I", str(ROOT / "include"),
                str(ROOT / "tests/skills_ekf_tests.cpp"),
                str(ROOT / "src/skills/ekf.cpp"), "-o", str(executable),
            ], check=True, cwd=ROOT)
            subprocess.run([str(executable)], check=True)

    def test_no_control_or_hardware_writes(self):
        core = (ROOT / "src/skills/ekf.cpp").read_text()
        self.assertNotIn("pros::", core)
        self.assertNotIn("lemlib::", core)
        adapter = (ROOT / "src/skills/shadow.cpp").read_text()
        for forbidden in ("chassis.setPose", "lemlib::setPose", "setDrive(",
                          "move_voltage", "reset_position", "controller.print"):
            self.assertNotIn(forbidden, adapter)
        self.assertIn("heading - previousHeading", adapter)
        self.assertIn("cfg::VERTICAL_POD_OFFSET", adapter)
        self.assertIn("cfg::HORIZONTAL_POD_OFFSET", adapter)
        self.assertIn("robot::odometryReady()", adapter)
        self.assertIn("robot::wallResetsConfigured()", adapter)
        self.assertIn("wallloc::observe", adapter)
        self.assertIn("filter.correctRange(observation.measured", adapter)
        self.assertIn("rangePeriodMs = 50", adapter)
        self.assertIn("now - previousMs > 100", adapter)
        self.assertIn("headingRaw != PROS_ERR_F", adapter)

    def test_only_explicit_new_sources(self):
        result = subprocess.run(["make", "--no-print-directory", "-s", "print-drive-sources"],
                                cwd=ROOT, check=True, capture_output=True, text=True)
        skills = [line.removeprefix("./") for line in result.stdout.splitlines()
                  if "/skills/" in line]
        self.assertEqual(skills, [])

    def test_no_driver_or_screen_autonomous_launch(self):
        main = (ROOT / "src/main.cpp").read_text()
        initialize = main[main.index("void initialize() {"):main.index("void disabled() {")]
        driver = main[main.index("void opcontrol() {"):]
        for source in (initialize, driver):
            for forbidden in ("runRoutine(", "runConfiguredAuton", "turnToHeading(",
                              "odomSpin", "startupAllowed", "shadow::", "AUTON_LIST"):
                self.assertNotIn(forbidden, source)
        self.assertIn("chassis.cancelAllMotions();", driver)
        self.assertIn("motiontest::driverArcade(throttle, steer)", driver)
        self.assertNotIn("ODOM_SPIN_AUTORUN", (ROOT / "include/robot/config.hpp").read_text())
        routes = (ROOT / "src/autons.cpp").read_text()
        dispatch = routes[routes.index("void runRoutine(int index) {"):]
        self.assertLess(dispatch.index("if (!pros::competition::is_autonomous()"),
                        dispatch.index("AUTON_LIST[index].run();"))
        self.assertIn("pros::competition::is_autonomous() && !pros::competition::is_disabled()", routes)
        self.assertNotIn("odomSpin", routes)
        self.assertNotIn("SpinTrace", routes)
        ui = (ROOT / "src/robot/screen_ui.cpp").read_text()
        for forbidden in ("runRoutine(", "runSelectedAuton", "requestTestRun",
                          "setDrive(", "move_voltage(", "turnToHeading(", "skills_localization"):
            self.assertNotIn(forbidden, ui)
        self.assertIn('"AUTON ONLY"', ui)

if __name__ == "__main__":
    unittest.main()
