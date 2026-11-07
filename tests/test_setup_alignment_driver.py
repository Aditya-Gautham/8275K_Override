"""Driver-only display and zero-output integration; no robot movement."""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class SetupAlignmentDriverTests(unittest.TestCase):
    def test_reference_and_original_evaluator(self):
        with tempfile.TemporaryDirectory() as directory:
            for source in (ROOT / "tests/setup_alignment_driver_tests.cpp",
                           ROOT / "tools/auton_setup_recorder/tests/alignment_tests.cpp"):
                binary = Path(directory) / source.stem
                subprocess.run(["clang++", "-std=c++20", "-Wall", "-Wextra", "-Werror",
                                "-I", str(ROOT / "include"),
                                "-I", str(ROOT / "tools/auton_setup_recorder/include"),
                                str(source), "-o", str(binary)], check=True)
                subprocess.run([str(binary)], check=True)

    def test_normal_driver_only_and_output_owner_lock(self):
        main = (ROOT / "src/main.cpp").read_text()
        driver = main.split("void opcontrol() {", 1)[1]
        self.assertIn("driverAlignmentTick(true);", driver)
        self.assertIn("ui::setTab(ui::TAB_ALIGN);", driver)
        loop = driver.split("while (driverEnabled())", 1)[1]
        # The independent manual claw stays usable even if motor handoff fails.
        self.assertLess(loop.index("manualClaw.updateDriverInput"), loop.index("if (!motionIdle)"))
        self.assertLess(loop.index("if (!motionIdle)"), loop.index("if constexpr (DRIVER_SETUP_ALIGNMENT)"))
        guarded = loop.split("if constexpr (DRIVER_SETUP_ALIGNMENT) {", 1)[1].split("} else {", 1)[0]
        self.assertIn("motiontest::driverArcade(0, 0)", guarded)
        self.assertIn("driverAlignmentTick();", guarded)
        self.assertNotIn("get_analog", guarded)
        self.assertNotIn("runRoutine(", driver)
        self.assertNotIn("autonomous();", driver)
        auton = main.split("void autonomous() {", 1)[1].split("void opcontrol()", 1)[0]
        self.assertNotIn("driverAlignmentTick", auton)
        runner = (ROOT / "src/robot/motion_runner.cpp").read_text()
        self.assertIn("if constexpr (DRIVER_SETUP_ALIGNMENT) zeroLocked();", runner)
        self.assertIn("DRIVER_SETUP_ALIGNMENT = false", (ROOT / "include/robot/competition.hpp").read_text()) # slot 8 is the setup tool

    def test_single_existing_odometry_and_front_only(self):
        main = (ROOT / "src/main.cpp").read_text()
        adapter = main.split("void driverAlignmentTick(bool enteringDriver = false) {", 1)[1].split("std::atomic<bool> testAuton", 1)[0]
        self.assertIn("if (enteringDriver) aligner = setup_recorder::Aligner{};", adapter)
        self.assertIn("cfg::PODS_INSTALLED && robot::odometryReady()", adapter)
        self.assertIn("reference.shouldCapture(healthy)", adapter)
        self.assertIn("chassis.setPose(setup_recorder::referenceX", adapter)
        self.assertIn("reference.valid(healthy)", adapter)
        self.assertIn("kDistanceSensors[cfg::DS_FRONT]", adapter)
        for forbidden in ("lemlib::update", "chassis.calibrate", "pros::Task", "DS_RIGHT", "DS_BACK", "DS_LEFT"):
            self.assertNotIn(forbidden, adapter)

    def test_display_read_only_and_no_screen_launch(self):
        source = (ROOT / "src/robot/screen_ui.cpp").read_text()
        display = source.split("void drawAlignment() {", 1)[1].split("void uiTask()", 1)[0]
        for forbidden in ("setPose", "move_voltage", "driverArcade", "runRoutine", "startTestAuton"):
            self.assertNotIn(forbidden, display)
        for label in ("CURRENT", "TARGET", "ERROR", "DRIVE LOCKED", "mechanism buttons still active", "RESTART AT REFERENCE"):
            self.assertIn(label, display)
        main = (ROOT / "src/main.cpp").read_text()
        start = main.split("bool robot::startTestAuton() {", 1)[1].split("void robot::stopTestAuton", 1)[0]
        self.assertIn("if (DRIVER_SETUP_ALIGNMENT ||", start)
        self.assertLess(start.index("if (DRIVER_SETUP_ALIGNMENT ||"), start.index("task_create"))
        self.assertIn("if (DRIVER_SETUP_ALIGNMENT) return; // R5", source)


if __name__ == "__main__":
    unittest.main()
