"""In-place turn benchmarks may run on provisional odometry; nothing else may."""
from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[1]


class CalibrationBenchmarkTests(unittest.TestCase):
    def test_only_turn_benchmarks_are_flagged(self):
        routes = (ROOT / "src/autons.cpp").read_text()
        registry = routes.split("const AutonRoutine AUTON_LIST[] = {", 1)[1].split("};", 1)[0]
        flagged = re.findall(r'\{"([^"]+)",\s*\w+,\s*false,\s*false,\s*true\}', registry)
        self.assertEqual(sorted(flagged), ["Pod Offset Spin", "Turn 135 CW", "Turn 180 CW", "Turn 90 CW"])
        self.assertIn("bool calibrationBenchmark = false;", (ROOT / "include/autons.h").read_text())

    def test_gate_is_scoped_and_always_cleared(self):
        main = (ROOT / "src/main.cpp").read_text()
        gate = main.split("bool robot::navigationReady() {", 1)[1].split("\n}\n", 1)[0]
        self.assertIn("robot::odometryReady() &&", gate)
        self.assertIn("calibrationRun.load() && robot::odometryCalibrationConfigured()", gate)
        routes = (ROOT / "src/autons.cpp").read_text()
        run = routes.split("void runRoutine(int index) {", 1)[1]
        self.assertIn("robot::setCalibrationRun(routine.calibrationBenchmark);", run)
        self.assertLess(run.index("robot::setCalibrationRun(routine.calibrationBenchmark);"), run.index("routine.run();"))
        self.assertLess(run.index("routine.run();"), run.index("robot::setCalibrationRun(false);"))
        cancel = routes.split("void cancelRoutine() {", 1)[1].split("\n}\n", 1)[0]
        self.assertIn("robot::setCalibrationRun(false);", cancel)
        # wall sensors are a separate decision and stay off until their mounts are checked
        self.assertIn("WALL_GEOMETRY_VALIDATED = false", (ROOT / "include/robot/config.hpp").read_text())


class PodSpinTests(unittest.TestCase):
    def test_solver(self):
        import subprocess, tempfile
        with tempfile.TemporaryDirectory(prefix="8275k-pod-spin-") as tmp:
            binary = str(Path(tmp) / "test")
            subprocess.run(["clang++", "-std=c++20", "-Wall", "-Wextra", "-Werror", "-I", str(ROOT / "include"),
                            str(ROOT / "tests/pod_spin_tests.cpp"), "-o", binary], check=True)
            subprocess.run([binary], check=True)

    def test_routine_uses_raw_sensors_and_one_direction(self):
        routes = (ROOT / "src/autons.cpp").read_text()
        body = routes.split("void podOffsetSpin() {", 1)[1].split("\n}\n", 1)[0]
        self.assertLess(body.index("robot::podSample()"), body.index("motiontest::runSequence("))
        self.assertIn("step.direction = 1;", body)
        self.assertIn("pod_spin::solve(before, robot::podSample())", body)
        self.assertIn("ui::reportPodSpin(result);", body)
        main = (ROOT / "src/main.cpp").read_text()
        sample = main.split("pod_spin::Sample robot::podSample() {", 1)[1].split("\n}\n", 1)[0]
        for call in ("vertical.getDistanceTraveled()", "horizontal.getDistanceTraveled()", "rotation * cfg::IMU_SCALE"):
            self.assertIn(call, sample)


if __name__ == "__main__":
    unittest.main()
