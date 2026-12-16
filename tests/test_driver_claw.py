"""Execute the production driver loop and claw adapter against host-only devices."""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class DriverClawTests(unittest.TestCase):
    def test_claw_and_y_return_controls_are_independent(self):
        source = (ROOT / "src/main.cpp").read_text()
        start = source.index("void opcontrol() {")
        # opcontrol is the final function; assert this to avoid copying unrelated code.
        driver = source[start:]
        self.assertTrue(driver.rstrip().endswith("}"))
        with tempfile.TemporaryDirectory(prefix="8275k-driver-claw-") as directory:
            directory = Path(directory)
            (directory / "opcontrol_under_test.inc").write_text(driver)
            executable = directory / "driver-claw"
            subprocess.run([
                "clang++", "-std=c++20", "-Wall", "-Wextra", "-Werror",
                "-fsanitize=address,undefined", "-g", "-I", str(directory),
                "-I", str(ROOT / "tests/fakes"), "-I", str(ROOT / "include"),
                str(ROOT / "tests/driver_claw_tests.cpp"),
                str(ROOT / "src/subsystems/claw.cpp"),
                str(ROOT / "src/subsystems/ratchet_claw.cpp"),
                str(ROOT / "src/subsystems/toggle_pistons.cpp"),
                "-o", str(executable),
            ], cwd=ROOT, check=True, timeout=60)
            subprocess.run([str(executable)], check=True, timeout=10)


if __name__ == "__main__":
    unittest.main()
