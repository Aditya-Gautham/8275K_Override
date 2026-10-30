"""Host valve tests and competition wiring checks; never actuates hardware."""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class TogglePistonsTests(unittest.TestCase):
    def test_valve_and_button_behavior(self):
        with tempfile.TemporaryDirectory(prefix="8275k-toggle-test-") as directory:
            executable = Path(directory) / "toggle-test"
            subprocess.run([
                "clang++", "-std=c++20", "-Wall", "-Wextra", "-Werror",
                "-I", str(ROOT / "tests/fakes"), "-I", str(ROOT / "include"),
                str(ROOT / "tests/toggle_pistons_tests.cpp"),
                str(ROOT / "src/subsystems/toggle_pistons.cpp"),
                str(ROOT / "src/subsystems/claw.cpp"), "-o", str(executable),
            ], cwd=ROOT, check=True)
            subprocess.run([str(executable)], check=True)

    def test_competition_and_driver_wiring(self):
        source = (ROOT / "src/main.cpp").read_text()
        self.assertEqual(source.count("robot::subsystems::TogglePistons togglePistons;"), 1)
        initialize = source.split("void initialize() {", 1)[1].split("void disabled()", 1)[0]
        self.assertLess(initialize.index("togglePistons.initialize()"), initialize.index("chassis.calibrate()"))
        disabled = source.split("void disabled() {", 1)[1].split("void competition_initialize()", 1)[0]
        self.assertNotIn("togglePistons", disabled)
        prematch = source.split("void competition_initialize() {", 1)[1].split("void autonomous()", 1)[0]
        self.assertIn("togglePistons.raise()", prematch)
        auton = source.split("void autonomous() {", 1)[1].split("void opcontrol()", 1)[0]
        self.assertLess(auton.index("if (!robot::autonomousEnabled()) return;"), auton.index("togglePistons.deploy()"))
        self.assertLess(auton.index("togglePistons.deploy()"), auton.index("cancelRoutine()"))
        self.assertLess(auton.index("togglePistons.deploy()"), auton.index("runRoutine("))
        driver = source.split("void opcontrol() {", 1)[1]
        self.assertIn("togglePistons.beginDriverControl(controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2) == 1)", driver)
        self.assertLess(driver.index("togglePistons.beginDriverControl"), driver.index("while (driverEnabled() && motionIdle)"))
        self.assertIn("togglePistons.updateDriverInput(driverEnabled(),", driver)
        for call in ("togglePistons.raise()", "togglePistons.deploy()", "togglePistons.initialize()"):
            self.assertNotIn(call, driver)
        stop = source.split("void stopAll()", 1)[1].split("bool driverEnabled()", 1)[0]
        self.assertNotIn("togglePistons", stop)
        self.assertNotIn("togglePistons", (ROOT / "src/autons.cpp").read_text())
        header = (ROOT / "include/main.h").read_text()
        self.assertIn('#include "subsystems/toggle_pistons.hpp"', header)
        self.assertIn("extern robot::subsystems::TogglePistons togglePistons;", header)


if __name__ == "__main__":
    unittest.main()
