"""Brain reset-history logic only; no live device, pose, or motor writes."""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]

class DistanceResetNoticeTests(unittest.TestCase):
    def test_notice_logic(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "notice-tests"
            subprocess.run([
                "clang++", "-std=c++20", "-Wall", "-Wextra", "-Werror",
                "-fsanitize=address,undefined", "-g",
                "-I", str(ROOT / "tests/wall_fakes"), "-I", str(ROOT / "include"),
                str(ROOT / "tests/distance_reset_notice_tests.cpp"), "-o", str(output),
            ], check=True, cwd=ROOT)
            subprocess.run([str(output)], check=True)

    def test_brain_only_nonblocking_publisher(self):
        source = (ROOT / "src/robot/screen_ui.cpp").read_text()
        publish = source[source.index("void reportDistanceReset("):
                         source.index("int selectedAutonIndex()")]
        self.assertIn(".publish(", publish)
        for forbidden in ("uiMutex", "controller.", "pros::delay", "get_distance", "move_voltage"):
            self.assertNotIn(forbidden, publish)
        self.assertIn("afterX - beforeX", publish)
        self.assertIn("afterY - beforeY", publish)
        tick = source[source.index("void controllerUiTick() {"):source.index("// PREMATCH tab")]
        self.assertNotIn("distanceReset", tick)
        for retained in ("Height:", "Angle:", "End H:", "End X:", "End Y:"):
            self.assertIn(retained, tick)
        self.assertNotIn("reportDistanceResetRejections", source)

if __name__ == "__main__":
    unittest.main()
