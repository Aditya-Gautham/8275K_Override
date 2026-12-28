from pathlib import Path
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]


class AutonSelectTests(unittest.TestCase):
    def test_paged_selector_and_bench_run_guard(self):
        source = (ROOT / "src/robot/screen_ui.cpp").read_text()
        begin = source.index("constexpr int BTN_COLS")
        end = source.index("// Autonomous pose / driver odometry diagnostics", begin)
        with tempfile.TemporaryDirectory(prefix="auton-select-") as folder:
            directory = Path(folder)
            (directory / "auton_select_under_test.inc").write_text(source[begin:end])
            output = directory / "test"
            subprocess.run([
                "clang++", "-std=c++20", "-Wall", "-Wextra", "-Werror", "-fsanitize=undefined",
                "-I", str(directory), str(ROOT / "tests/auton_select_tests.cpp"), "-o", str(output),
            ], check=True)
            subprocess.run([str(output)], check=True)
