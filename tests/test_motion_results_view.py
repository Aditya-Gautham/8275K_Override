from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[1]

class MotionResultsViewTests(unittest.TestCase):
    def test_shared_formatter(self):
        with tempfile.TemporaryDirectory(prefix="8275k-results-") as folder:
            exe=Path(folder)/"test"
            subprocess.run(["clang++","-std=c++20","-Wall","-Wextra","-Werror",
                "-I",str(ROOT/"include"),str(ROOT/"tests/motion_results_view_tests.cpp"),"-o",str(exe)],check=True)
            subprocess.run([str(exe)],check=True)

    def test_compact_ui_only(self):
        source=(ROOT/"src/robot/screen_ui.cpp").read_text()
        start=source.index("void drawResults() {")
        draw=source[start:source.index("// task",start)]
        self.assertIn("motion_results_view::format(r)",draw)
        self.assertIn("motion_results_view::perPage",draw)
        for old in ("r.request.label", "r.elapsedMs", "r.positionError", "r.headingError", "Center goal:"):
            self.assertNotIn(old,draw)
        for actuation in ("moveToPoint(", "setDrive(", "setPose(", "move_voltage("):
            self.assertNotIn(actuation,draw)
        self.assertIn("resultsPages.move(-1)",draw)
        self.assertIn("resultsPages.move(1)",draw)
        self.assertIn("touchResults(touch.x,touch.y)",source)
        self.assertNotIn("(pros::millis() / 5000) % pages",draw)

if __name__=="__main__":unittest.main()
