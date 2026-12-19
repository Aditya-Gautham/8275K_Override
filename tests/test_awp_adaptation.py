"""Branch integration contracts; these do not establish physical route accuracy."""
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]


class AwpAdaptationTests(unittest.TestCase):
    def test_turn_adapter_has_no_competing_motor_owner(self):
        adapter = (ROOT / "src/lemlib/chassis/motions/turnToPoint.cpp").read_text()
        self.assertIn("turnToHeading(target, timeout, heading, async)", adapter)
        for forbidden in ("pros::Task", "leftMotors", "rightMotors", "requestMotionStart"):
            self.assertNotIn(forbidden, adapter)

    def test_elims_waits_check_autonomous_ownership(self):
        routes = (ROOT / "src/autons.cpp").read_text()
        active = routes.split("void elims() {", 1)[1].split("void swingBenchmark()", 1)[0]
        self.assertNotIn("pros::delay(", active)
        self.assertIn("if (!waitAuton(550)) return;", active)
        wait = routes.split("bool waitAuton(", 1)[1].split("bool routeReady()", 1)[0]
        self.assertIn("if (!motiontest::allowed()) return false;", wait)
        self.assertIn("remaining < 10 ? remaining : 10", wait)


if __name__ == "__main__":
    unittest.main()
