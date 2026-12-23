"""Skills call-site contracts; no robot connection or physical accuracy claims."""
from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[1]


class SkillsWallResetTests(unittest.TestCase):
    def test_only_calibrated_axis_resets_run_at_stopped_dock(self):
        source = (ROOT / "src/autons.cpp").read_text()
        routines = source.split("void elims() {", 1)[1].split(
            "\n// test / tuning routines", 1)[0]
        skills = source.split("void progSkills() {", 1)[1].split(
            "\n// test / tuning routines", 1)[0]
        active_routines = re.sub(r"/\*.*?\*/|//[^\n]*", "", routines, flags=re.S)
        active = re.sub(r"/\*.*?\*/|//[^\n]*", "", skills, flags=re.S)
        self.assertNotIn("wallReset(", active_routines)
        self.assertNotIn("chassis.setPose(", active)
        self.assertNotIn("resetY(", active)
        self.assertEqual(active.count("startPose("), 1)
        first_dock = active.index("chassis.turnToPoint(58.5, -9.5")
        self.assertNotIn("resetXFromRight(", active[:first_dock])
        self.assertEqual(active.count("resetXFromRight();"), 2)
        self.assertEqual(active.count("resetYFromBack();"), 2)
        self.assertEqual(len(re.findall(
            r"chassis\.waitUntilDone\(\);\s+claw\.close\(\{\.liftAssist = false\}\);\s+"
            r"resetXFromRight\(\);\s+resetYFromBack\(\);\s+pros::delay\(500\);", active)), 2)

    def test_mask_frame_and_axis_guards_are_preserved(self):
        source = (ROOT / "src/autons.cpp").read_text()
        mask = source.split("constexpr uint8_t MATCHLOADER_WALL_SENSORS =", 1)[1].split(";", 1)[0]
        self.assertNotIn("DS_BACK", mask)
        self.assertIn("wallloc::maskOf(cfg::DS_RIGHT)", mask)
        self.assertNotIn("DS_FRONT", mask)
        self.assertNotIn("DS_LEFT", mask)
        self.assertIn("ROUTE_FRAME_Y_OFFSET = -48", source)
        self.assertIn("WALL_RESET_MAX_CORRECTION = 6", source)
        self.assertIn("int wallReset(uint8_t sensorMask = wallloc::ALL_SENSORS, bool clearWallVerified = false)", source)
        self.assertIn("before.y + ROUTE_FRAME_Y_OFFSET", source)
        self.assertIn("after.y -= ROUTE_FRAME_Y_OFFSET", source)
        self.assertIn("useX ? after.x : before.x", source)
        self.assertIn("useY ? after.y : before.y", source)
        self.assertIn("std::fabs(dx) <= WALL_RESET_MAX_CORRECTION", source)
        self.assertIn("std::fabs(dy) <= WALL_RESET_MAX_CORRECTION", source)
        self.assertIn("chassis.setPose(newX, newY, before.theta)", source)


if __name__ == "__main__":
    unittest.main()
