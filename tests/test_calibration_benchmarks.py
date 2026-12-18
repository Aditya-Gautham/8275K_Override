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
        self.assertEqual(sorted(flagged), ["Turn 135 CW", "Turn 180 CW", "Turn 90 CW"])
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
        # the geometry itself stays unvalidated until someone decides otherwise
        self.assertIn("ODOMETRY_GEOMETRY_VALIDATED = false", (ROOT / "include/robot/config.hpp").read_text())


if __name__ == "__main__":
    unittest.main()
