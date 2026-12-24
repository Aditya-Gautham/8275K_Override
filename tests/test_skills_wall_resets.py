"""Skills call-site contracts; no robot connection or physical accuracy claims."""
from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[1]


class SkillsWallResetTests(unittest.TestCase):
    def test_autonomous_wall_resets_are_temporarily_disabled(self):
        source = (ROOT / "src/autons.cpp").read_text()
        routines = source.split("void elims() {", 1)[1].split(
            "\n// test / tuning routines", 1)[0]
        skills = source.split("void progSkills() {", 1)[1].split(
            "\n// test / tuning routines", 1)[0]
        active_routines = re.sub(r"/\*.*?\*/|//[^\n]*", "", routines, flags=re.S)
        active = re.sub(r"/\*.*?\*/|//[^\n]*", "", skills, flags=re.S)
        self.assertNotIn("wallReset(", active_routines)
        self.assertNotIn("chassis.setPose(", skills)
        self.assertEqual(active.count("startPose("), 0)
        self.assertIn("if (!runFourPinSkillsOpener()) return;", active)
        call = "wallReset(MATCHLOADER_WALL_SENSORS, true)"
        commented = re.findall(
            r"^\s*//\s*if \(motiontest::stopped\(\)\) " + re.escape(call) + r";",
            skills, flags=re.M)
        self.assertEqual(len(commented), 7)
        # Disabling the reset does not remove the existing settle or permission checks.
        self.assertEqual(skills.count("if (!waitAuton(200)) return;"), 7)
        self.assertEqual(skills.count("if (!motiontest::allowed()) return;"), 7)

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
