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

    def test_forward_48_autonomous_only_configuration(self):
        routes = (ROOT / "src/autons.cpp").read_text()
        routine = routes[routes.index("void forward48() {"):routes.index("/**", routes.index("void forward48() {"))]
        self.assertTrue(routine.lstrip().startswith("void forward48() {\n    if (!routeReady()) return;"))
        self.assertIn('"Forward 48", motiontest::Kind::Point, {0, 48, 0}, 5000', routine)
        self.assertIn('motiontest::runSequence("Forward 48", {0, 0, 0}', routine)
        self.assertIn("motiontest::TimeoutPolicy::Continue", routine)
        self.assertNotIn("chassis.moveToPoint(", routine)
        for forbidden in ("turnTo", "manualClaw", "cascade_bringup::", "distanceOdom", "async = true"):
            self.assertNotIn(forbidden, routine)
        registry = routes[routes.index("const AutonRoutine AUTON_LIST[]") : routes.index("const int AUTON_COUNT")]
        self.assertLess(registry.index('{"None", autonNone}'), registry.index('{"Forward 48", forward48}'))
        self.assertIn("DEFAULT_AUTON_INDEX = 5", (ROOT / "include/autons.h").read_text())
        self.assertIn("int autonIndex = DEFAULT_AUTON_INDEX;", (ROOT / "src/robot/screen_ui.cpp").read_text())
        self.assertIn("index == DEFAULT_AUTON_INDEX || index == FORWARD_TEST_INDEX || index == TURN_90_TEST_INDEX", routes)
        self.assertIn("&& robot::navigationReady()", routes)

    def test_retained_turn_90_autonomous_only(self):
        routes=(ROOT/"src/autons.cpp").read_text()
        routine=routes[routes.index("void turn90() {"):routes.index("void forward48() {")]
        self.assertIn("if (!routeReady()) return;",routine)
        self.assertIn('"Turn 90 CW", motiontest::Kind::Turn, {0, 0, 90}, 5000',routine)
        self.assertIn("step.pidSelector = 0",routine)
        self.assertIn("step.direction = 1",routine)
        self.assertIn('"Turn 90 CW", {0, 0, 0}, &step, 1',routine)
        self.assertIn("motiontest::TimeoutPolicy::Abort",routine)
        self.assertIn('{"Turn 90 CW", turn90}',routes)
        self.assertIn("FORWARD_TEST_INDEX = 2",(ROOT/"include/autons.h").read_text())
        for forbidden in ("chassis.turnToHeading(","moveToPoint(","manualClaw","cascade_bringup::","for ("):
            self.assertNotIn(forbidden,routine)

    def test_retained_turn_180_uses_180_preset(self):
        routes=(ROOT/"src/autons.cpp").read_text()
        routine=routes[routes.index("void turn180() {"):routes.index("void turn90() {")]
        self.assertIn("if (!routeReady()) return;",routine)
        self.assertIn('"Turn 180 CW", motiontest::Kind::Turn, {0, 0, 180}, 5000',routine)
        self.assertIn("step.pidSelector = 3",routine)
        self.assertIn("step.direction = 1",routine)
        self.assertIn('"Turn 180 CW", {0, 0, 0}, &step, 1',routine)
        self.assertIn("motiontest::TimeoutPolicy::Abort",routine)
        registry=routes[routes.index("const AutonRoutine AUTON_LIST[]"):routes.index("const int AUTON_COUNT")]
        self.assertIn('{"Turn 180 CW", turn180}',registry)
        self.assertIn("TURN_180_TEST_INDEX = 4",(ROOT/"include/autons.h").read_text())
        self.assertIn("TURN_90_TEST_INDEX = 3",(ROOT/"include/autons.h").read_text())
        for forbidden in ("chassis.turnToHeading(","moveToPoint(","manualClaw","cascade_bringup::","for ("):
            self.assertNotIn(forbidden,routine)

    def test_retained_135_and_deferred_45_short_preset(self):
        routes=(ROOT/"src/autons.cpp").read_text()
        for angle,selector,next_function in [(135,2,"turn45"),(45,1,"turn180")]:
            routine=routes[routes.index(f"void turn{angle}() {{"):routes.index(f"void {next_function}() {{")]
            self.assertIn("if (!routeReady()) return;",routine)
            self.assertIn(f'"Turn {angle} CW", motiontest::Kind::Turn, {{0, 0, {angle}}}, 5000',routine)
            self.assertIn(f"step.pidSelector = {selector}",routine)
            self.assertIn("step.direction = 1",routine)
            self.assertIn(f'"Turn {angle} CW", {{0, 0, 0}}, &step, 1',routine)
            self.assertIn("motiontest::TimeoutPolicy::Abort",routine)
            self.assertEqual(routine.count("motiontest::runSequence("),1)
            for forbidden in ("chassis.turnToHeading(","moveToPoint(","manualClaw","cascade_bringup::","for ("):
                self.assertNotIn(forbidden,routine)
        registry=routes[routes.index("const AutonRoutine AUTON_LIST[]"):routes.index("const int AUTON_COUNT")]
        self.assertLess(registry.index('{"Turn 135 CW", turn135}'),registry.index('{"Forward 48", forward48}'))
        self.assertNotIn('{"Turn 45 CW", turn45}',registry)
        self.assertIn('{"Elims Opener", elims}',registry)
        self.assertIn("ELIMS_OPENER_INDEX = 5",(ROOT/"include/autons.h").read_text())
        self.assertIn("DEFAULT_AUTON_INDEX = 5",(ROOT/"include/autons.h").read_text())
        self.assertIn("TURN_135_TEST_INDEX = 1",(ROOT/"include/autons.h").read_text())
        self.assertIn("index == TURN_135_TEST_INDEX",routes)
        self.assertIn("index == TURN_180_TEST_INDEX || index == ELIMS_OPENER_INDEX",routes)


if __name__ == "__main__":
    unittest.main()
