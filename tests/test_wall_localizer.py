"""Host tests for actual wall-reset source; no USB or hardware operation."""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]

class WallLocalizerTests(unittest.TestCase):
    def test_actual_wall_localizer(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "wall-tests"
            subprocess.run([
                "clang++", "-std=c++20", "-Wall", "-Wextra", "-Werror",
                "-fsanitize=address,undefined", "-g",
                "-I", str(ROOT / "tests/wall_fakes"), "-I", str(ROOT / "include"),
                str(ROOT / "tests/wall_localizer_tests.cpp"),
                str(ROOT / "src/robot/wall_localizer.cpp"), "-o", str(output),
            ], check=True, cwd=ROOT)
            subprocess.run([str(output)], check=True)

if __name__ == "__main__":
    unittest.main()
