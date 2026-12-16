"""Run the bench-test controller with synthetic P6 feedback, no PROS devices."""

from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class CascadeBreakawayTest(unittest.TestCase):
    def test_controller(self):
        with tempfile.TemporaryDirectory(prefix="cascade-breakaway-") as temp:
            binary = Path(temp) / "test"
            subprocess.run(["clang++", "-std=c++20", "-Wall", "-Wextra", "-Werror",
                            "-I", str(ROOT / "include"),
                            str(ROOT / "tests/cascade_breakaway_tests.cpp"), "-o", str(binary)],
                           check=True)
            subprocess.run([str(binary)], check=True)
