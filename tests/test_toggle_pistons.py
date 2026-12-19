"""Host valve tests and competition wiring checks; never actuates hardware."""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class TogglePistonsTests(unittest.TestCase):
    def test_valve_and_button_behavior(self):
        with tempfile.TemporaryDirectory(prefix="8275k-toggle-test-") as directory:
            executable = Path(directory) / "toggle-test"
            subprocess.run([
                "clang++", "-std=c++20", "-Wall", "-Wextra", "-Werror",
                "-I", str(ROOT / "tests/fakes"), "-I", str(ROOT / "include"),
                str(ROOT / "tests/toggle_pistons_tests.cpp"),
                str(ROOT / "src/subsystems/toggle_pistons.cpp"),
                str(ROOT / "src/subsystems/claw.cpp"), "-o", str(executable),
            ], cwd=ROOT, check=True)
            subprocess.run([str(executable)], check=True)

    def test_legacy_valve_is_not_owned_by_competition_firmware(self):
        source = (ROOT / "src/main.cpp").read_text()
        header = (ROOT / "include/main.h").read_text()
        routes = (ROOT / "src/autons.cpp").read_text()
        self.assertNotRegex(source + header + routes, r"\b(?:TogglePistons|togglePistons)\b")
        self.assertNotIn("subsystems/toggle_pistons", (ROOT / "Makefile").read_text())


if __name__ == "__main__":
    unittest.main()
