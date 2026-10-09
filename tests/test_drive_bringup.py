#!/usr/bin/env python3
"""Check team-aligned firmware, hardware overrides and unchanged LemLib."""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class DriveBringupTests(unittest.TestCase):
    def test_source_isolation(self):
        result = subprocess.run(
            ["make", "--no-print-directory", "-s", "print-drive-sources"],
            cwd=ROOT, check=True, capture_output=True, text=True)
        sources = [Path(line.removeprefix("./")) for line in result.stdout.splitlines()]
        self.assertIn(Path("src/main.cpp"), sources)
        self.assertIn(Path("src/autons.cpp"), sources)
        self.assertIn(Path("src/bringup/cascade.cpp"), sources)
        self.assertIn(Path("src/cascade/estimator.cpp"), sources)
        self.assertIn(Path("src/lemlib/chassis/opcontrol.cpp"), sources)
        self.assertIn(Path("src/lemlib/driveCurve.cpp"), sources)
        allowed = {Path(p) for p in (
            "src/main.cpp", "src/autons.cpp", "src/bringup/cascade.cpp", "src/cascade/estimator.cpp",
            "src/robot/distance_odom.cpp", "src/robot/wall_localizer.cpp",
            "src/robot/screen_ui.cpp", "src/robot/telemetry.cpp")}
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
            self.assertNotIn(forbidden, symbols)
        self.assertIn("cascade_bringup::updateDriverInputs", symbols)
        self.assertIn("cascade_estimation::Estimator::update", symbols)
        self.assertIn("robot::navigationReady", symbols)
        self.assertIn("ui::start", symbols)
        for device in ("intake", "cascade", "wrist", "klaw", "liftRotation",
                       "distanceFront", "distanceBack", "distanceLeft", "distanceRight"):
            self.assertFalse(any(line.endswith(" " + device) for line in symbols.splitlines()), device)

    def test_remote_lemlib_preserved(self):
        changed = subprocess.run(["git", "diff", "--name-only", "e205ee5", "--",
                                  "src/lemlib", "include/lemlib"], cwd=ROOT, check=True,
                                 capture_output=True, text=True)
        self.assertEqual(changed.stdout.strip(), "", "Keep team PID/motion implementation unchanged")
        baseline = subprocess.run(["git", "show", "e205ee5:src/main.cpp"], cwd=ROOT,
                                  check=True, capture_output=True, text=True).stdout
        current = (ROOT / "src/main.cpp").read_text()
        def settings(source):
            return source[source.index("lemlib::ControllerSettings linearController("):
                          source.index("// with pods:")]
        self.assertEqual(settings(current), settings(baseline), "Retain every team PID setting")

    def test_navigation_and_hardware_configuration(self):
        with tempfile.TemporaryDirectory(prefix="8275k-config-test-") as directory:
            executable = Path(directory) / "config-test"
            subprocess.run(["clang++", "-std=c++20", "-Wall", "-Wextra", "-Werror",
                            "-I", str(ROOT / "include"), str(ROOT / "tests/team_config_tests.cpp"),
                            "-o", str(executable)], cwd=ROOT, check=True)
            subprocess.run([str(executable)], check=True)


if __name__ == "__main__":
    unittest.main()
