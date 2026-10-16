#!/usr/bin/env python3
"""Check team-aligned firmware, hardware overrides and unchanged LemLib."""
from pathlib import Path
import subprocess
import re
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class DriveBringupTests(unittest.TestCase):
    def test_controller_cascade_display(self):
        source = (ROOT / "src/robot/screen_ui.cpp").read_text()
        display = source[source.index("void controllerUiTick() {"):
                         source.index("// PREMATCH tab")]
        for field in ("lift.encoder.heightIn", "lift.encoder.externalDegrees"):
            self.assertIn(field, display)
        for label in ("Height:", "Angle:", "ODOM UNAVAILABLE", "O X%.1f Y%.1f", "O H%+.1fdeg"):
            self.assertIn(label, display)
        for obsolete in ("getDivergence", "AUTON_LIST", "diagResult", "fmod", "remainder", "rawInputDegrees"):
            self.assertNotIn(obsolete, display)
        self.assertIn('"%-20s"', display)
        self.assertEqual(display.count("UNKNOWN"), 2)
        self.assertIn("chassis.getPose()", display)
        self.assertIn("robot::odometryReady()", display)
        self.assertNotIn("skills_localization", display)
        self.assertNotIn("estimatePose", display)

    def test_cascade_device_startup_zero(self):
        adapter = (ROOT / "src/subsystems/cascade.cpp").read_text()
        self.assertIn("bool startupPositionZeroed = false", adapter)
        self.assertIn("if (!startupPositionZeroed)", adapter)
        self.assertIn("startupPositionZeroed = rotation.reset_position() == 1", adapter)
        self.assertEqual(adapter.count("rotation.reset_position()"), 1)
        self.assertIn("rotation.get_position()", adapter)
        self.assertNotIn("rotation.get_angle()", adapter)

    def test_controller_button_assignments(self):
        source = (ROOT / "src/main.cpp").read_text()
        buttons = re.findall(r"get_digital(?:_new_press)?\s*\(\s*(?:pros::)?E_CONTROLLER_DIGITAL_(\w+)", source)
        self.assertEqual(set(buttons), {"B", "Y", "L1", "L2"})
        adapter = (ROOT / "src/subsystems/cascade.cpp").read_text()
        self.assertNotIn("captureTask", adapter)
        self.assertNotIn("lift-capture", adapter)

    def test_source_isolation(self):
        result = subprocess.run(
            ["make", "--no-print-directory", "-s", "print-drive-sources"],
            cwd=ROOT, check=True, capture_output=True, text=True)
        sources = [Path(line.removeprefix("./")) for line in result.stdout.splitlines()]
        self.assertIn(Path("src/main.cpp"), sources)
        self.assertIn(Path("src/autons.cpp"), sources)
        self.assertIn(Path("src/subsystems/cascade.cpp"), sources)
        self.assertIn(Path("src/subsystems/claw.cpp"), sources)
        self.assertIn(Path("src/cascade/estimator.cpp"), sources)
        self.assertIn(Path("src/lemlib/chassis/opcontrol.cpp"), sources)
        self.assertIn(Path("src/lemlib/driveCurve.cpp"), sources)
        allowed = {Path(p) for p in (
            "src/main.cpp", "src/autons.cpp", "src/subsystems/cascade.cpp", "src/subsystems/claw.cpp",
            "src/cascade/estimator.cpp",
            "src/robot/distance_odom.cpp", "src/robot/wall_localizer.cpp",
            "src/robot/screen_ui.cpp", "src/robot/telemetry.cpp",
            "src/robot/motion_runner.cpp", "src/robot/motion_log.cpp")}
        self.assertTrue(all(str(p).startswith("src/lemlib/") or p in allowed for p in sources))
        self.assertEqual(sum(p.name == "main.cpp" for p in sources), 1)

    def test_configuration_and_real_curves(self):
        with tempfile.TemporaryDirectory(prefix="8275k-drive-test-") as directory:
            executable = Path(directory) / "drive-test"
            subprocess.run([
                "clang++", "-std=c++20", "-Wall", "-Wextra", "-Werror",
                "-I", str(ROOT / "include"),
                str(ROOT / "tests/drive_bringup_tests.cpp"),
                str(ROOT / "src/lemlib/driveCurve.cpp"), "-o", str(executable),
            ], check=True, cwd=ROOT)
            subprocess.run([str(executable)], check=True)

    def test_cascade_control_and_encoder(self):
        with tempfile.TemporaryDirectory(prefix="8275k-cascade-test-") as directory:
            executable = Path(directory) / "cascade-test"
            subprocess.run([
                "clang++", "-std=c++20", "-Wall", "-Wextra", "-Werror",
                "-I", str(ROOT / "include"),
                str(ROOT / "tests/cascade_bringup_tests.cpp"),
                str(ROOT / "src/cascade/estimator.cpp"), "-o", str(executable),
            ], check=True, cwd=ROOT)
            subprocess.run([str(executable)], check=True)

    def test_built_firmware_isolation(self):
        firmware = ROOT / "bin/hot.package.elf"
        self.assertTrue(firmware.exists(), "Build with make before running firmware checks")
        result = subprocess.run(["arm-none-eabi-nm", "-C", str(firmware)],
                                check=True, capture_output=True, text=True)
        symbols = result.stdout
        for callback in ("initialize", "disabled", "competition_initialize", "autonomous", "opcontrol"):
            self.assertTrue(any(line.split()[-2:] == ["T", callback]
                                for line in symbols.splitlines()), callback)
        for forbidden in ("localization::", "wrist_coordination::", "SkillsShadowEkf",
                          "claw_control::", "lift::", "SimulatedLocalizationIO"):
            self.assertFalse(re.search(r"(?<![A-Za-z0-9_])" + re.escape(forbidden), symbols),
                             f"Legacy symbol family present: {forbidden}")
        self.assertIn("cascade_bringup::updateDriverInputs", symbols)
        self.assertIn("robot::subsystems::Claw::updateDriverInput", symbols)
        self.assertIn("cascade_estimation::Estimator::update", symbols)
        self.assertIn("robot::navigationReady", symbols)
        self.assertIn("ui::start", symbols)
        for forbidden in ("skills_localization::", "odomSpinTest", "SpinTrace",
                          "ui::testAutonActive", "ui::acknowledgeTestPause", "runSelectedAuton"):
            self.assertNotIn(forbidden, symbols)
        for device in ("intake", "cascade", "wrist", "klaw", "liftRotation",
                       "distanceFront", "distanceBack", "distanceLeft", "distanceRight"):
            self.assertFalse(any(line.endswith(" " + device) for line in symbols.splitlines()), device)

    def test_manual_claw(self):
        with tempfile.TemporaryDirectory(prefix="8275k-claw-test-") as directory:
            executable = Path(directory) / "claw-test"
            subprocess.run([
                "clang++", "-std=c++20", "-Wall", "-Wextra", "-Werror",
                "-I", str(ROOT / "tests/fakes"), "-I", str(ROOT / "include"),
                str(ROOT / "tests/manual_claw_tests.cpp"),
                str(ROOT / "src/subsystems/claw.cpp"), "-o", str(executable),
            ], check=True, cwd=ROOT)
            subprocess.run([str(executable)], check=True)

    def test_claw_mode_integration(self):
        source = (ROOT / "src/main.cpp").read_text()
        self.assertEqual(source.count("robot::subsystems::Claw manualClaw;"), 1)
        self.assertEqual(source.count("manualClaw.initialize()"), 1)
        driver = source[source.index("void opcontrol() {"):]
        self.assertIn("manualClaw.beginDriverControl", driver)
        self.assertLess(driver.index("manualClaw.beginDriverControl"), driver.index("while (driverEnabled() && motionIdle)"))
        self.assertIn("manualClaw.updateDriverInput", driver)
        callbacks = source[source.index("void disabled() {"):source.index("void opcontrol() {")]
        self.assertNotIn("manualClaw", callbacks) # mode changes retain the valve command
        all_stop = source[source.index("void stopAll()"):source.index("bool driverEnabled()")]
        self.assertNotIn("manualClaw", all_stop)

    def test_cascade_return_home(self):
        with tempfile.TemporaryDirectory(prefix="8275k-home-test-") as directory:
            executable = Path(directory) / "home-test"
            subprocess.run(["clang++", "-std=c++20", "-Wall", "-Wextra", "-Werror",
                            "-I", str(ROOT / "include"), str(ROOT / "tests/cascade_home_tests.cpp"),
                            "-o", str(executable)], cwd=ROOT, check=True)
            subprocess.run([str(executable)], check=True)

    def test_y_macro_integration(self):
        source = (ROOT / "src/main.cpp").read_text()
        self.assertNotIn("E_CONTROLLER_DIGITAL_DOWN", source)
        self.assertIn("bool yWasHeld = controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y)", source)
        self.assertIn("yHeld && !yWasHeld", source)
        self.assertIn("!homeWasActive && !yPressed", source)
        driver = source[source.index("void opcontrol() {"):]
        self.assertLess(driver.index("manualClaw.open()"), driver.index("cascade_bringup::updateDriverInputs"))
        adapter = (ROOT / "src/subsystems/cascade.cpp").read_text()
        self.assertIn("returnHome.cancel()", adapter)
        self.assertIn("gated.positive || gated.negative", adapter)
        self.assertIn("control.setVoltage(returnHome.state().commandMv)", adapter)

    def test_remote_lemlib_preserved(self):
        changed = subprocess.run(["git", "diff", "--name-only", "e205ee5", "--",
                                  "src/lemlib", "include/lemlib"], cwd=ROOT, check=True,
                                 capture_output=True, text=True)
        self.assertEqual(set(changed.stdout.splitlines()), {
            "include/lemlib/chassis/chassis.hpp", "src/lemlib/chassis/chassis.cpp",
            "src/lemlib/chassis/motions/moveToPoint.cpp", "src/lemlib/chassis/motions/turnToHeading.cpp",
            "src/lemlib/chassis/motions/turnToPoint.cpp",
            "src/lemlib/chassis/motions/moveToPose.cpp", "src/lemlib/chassis/motions/swingToHeading.cpp"},
            "Only the reviewed motion-lifecycle/selector integration may change LemLib")
        baseline = subprocess.run(["git", "show", "e205ee5:src/main.cpp"], cwd=ROOT,
                                  check=True, capture_output=True, text=True).stdout
        config = (ROOT / "include/robot/motion_config.hpp").read_text()
        names={"linearController":"linear", "angularController":"angular", "headingController":"heading",
               "linearControllerCurve":"linearCurve", "angularControllerShort":"angularShort",
               "angularController135":"angular135", "angularController180":"angular180", "headingControllerCurve":"headingCurve"}
        for old,new in names.items():
            text=re.search(r"ControllerSettings "+old+r"\((.*?)\);",baseline,re.S).group(1)
            text=re.sub(r"//[^\n]*","",text)
            before=[float(x.strip()) for x in text.split(",")]
            after=[float(x.strip().removesuffix("f")) for x in re.search(r"Gains "+new+r"\{([^}]+)\}",config).group(1).split(",")]
            if new=="linear":
                # Authorized Forward 24 endpoint-band refinement only.
                before[4],before[6]=0.5,0.75
            self.assertEqual(before,after,old)

    def test_navigation_and_hardware_configuration(self):
        with tempfile.TemporaryDirectory(prefix="8275k-config-test-") as directory:
            executable = Path(directory) / "config-test"
            subprocess.run(["clang++", "-std=c++20", "-Wall", "-Wextra", "-Werror",
                            "-I", str(ROOT / "include"), str(ROOT / "tests/team_config_tests.cpp"),
                            "-o", str(executable)], cwd=ROOT, check=True)
            subprocess.run([str(executable)], check=True)


if __name__ == "__main__":
    unittest.main()
