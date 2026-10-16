"""Branch integration contracts; these do not establish physical route accuracy."""
from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[1]


class AwpAdaptationTests(unittest.TestCase):
    def test_log_seed_matches_current_operator_route(self):
        routes = (ROOT / "src/autons.cpp").read_text()
        local = routes.split("void elims() {", 1)[1].split("/*", 1)[0]
        seed = tuple(float(v.strip()) for v in re.search(
            r"chassis\.setPose\(([^)]+)\)", local).group(1).split(","))
        seeds = re.findall(r'runAuton\("(?:Elims Opener|Solo AWP)", \{([^}]+)\}', routes)
        self.assertEqual(len(seeds), 2)
        for logged in seeds:
            self.assertEqual(tuple(float(v.strip().removesuffix("f")) for v in logged.split(",")), seed)
        # Do not pin hand-tuned route targets/options to the original import.

    def test_both_selector_slots_owned_and_no_new_launch_path(self):
        routes = (ROOT / "src/autons.cpp").read_text()
        dispatch = routes.split("void runRoutine(int index)", 1)[1]
        self.assertIn('runAuton("Elims Opener",', dispatch)
        self.assertIn('runAuton("Solo AWP",', dispatch)
        self.assertIn("index == SOLO_AWP_INDEX) && robot::navigationReady()", routes)
        self.assertIn("is_autonomous()", dispatch)
        self.assertIn("is_disabled()", dispatch)
        wrapper = routes.split("void soloAWP() {", 1)[1].split("void leftQual()", 1)[0]
        self.assertIn("elims();", wrapper)
        self.assertNotIn("chassis.setPose", wrapper)
        main = (ROOT / "src/main.cpp").read_text()
        self.assertEqual(main.count("runRoutine("), 1)

    def test_turn_adapter_has_no_competing_motor_owner(self):
        adapter = (ROOT / "src/lemlib/chassis/motions/turnToPoint.cpp").read_text()
        self.assertIn("turnToHeading(target, timeout, heading, async)", adapter)
        for forbidden in ("pros::Task", "leftMotors", "rightMotors", "requestMotionStart"):
            self.assertNotIn(forbidden, adapter)

    def test_delayed_claw_commands_check_autonomous_ownership(self):
        routes = (ROOT / "src/autons.cpp").read_text()
        active = routes.split("void elims() {", 1)[1].split("/*", 1)[0]
        self.assertNotIn("pros::delay(", active)
        for statement in re.findall(r"[^\n]*manualClaw\.(?:open|close)\(\);", active):
            self.assertIn("if (!motiontest::allowed()) return;\n" + statement, active)
        wait = routes.split("bool waitAuton(", 1)[1].split("bool routeReady()", 1)[0]
        self.assertIn("if (!motiontest::allowed()) return false;", wait)
        self.assertIn("remaining < 10 ? remaining : 10", wait)


if __name__ == "__main__":
    unittest.main()
