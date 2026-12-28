from pathlib import Path
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]


class DriveMotorBenchTests(unittest.TestCase):
    def test_real_output_logic_and_summary(self):
        runner = (ROOT / "src/robot/motion_runner.cpp").read_text()
        start = runner.index("bool benchFieldEnabled()")
        end = runner.index("int benchDrivePort(", start)
        self.assertIn("driving = driveBenchOutputTick();", runner[runner.index("void outputs()"):])
        with tempfile.TemporaryDirectory(prefix="drive-motor-bench-") as folder:
            directory = Path(folder)
            (directory / "motor_bench_output_under_test.inc").write_text(runner[start:end])
            output = directory / "test"
            subprocess.run([
                "clang++", "-std=c++20", "-Wall", "-Wextra", "-Werror", "-fsanitize=undefined",
                "-I", str(directory), "-I", str(ROOT / "include"),
                str(ROOT / "tests/drive_motor_bench_tests.cpp"), "-o", str(output),
            ], check=True)
            subprocess.run([str(output)], check=True)

    def test_bench_cannot_launch_as_local_auton(self):
        autons = (ROOT / "src/autons.cpp").read_text()
        self.assertIn('{"Drive Motor Bench", driveMotorBench, false, true}', autons)
        main = (ROOT / "src/main.cpp").read_text()
        local_entries = main[main.index("bool robot::startTestAuton()"):main.index("void robot::stopTestAuton()")]
        self.assertEqual(local_entries.count("fieldOnlyBench) return false"), 2)
