"""Host tests for actual wall-reset source; no USB or hardware operation."""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]

class WallLocalizerTests(unittest.TestCase):
    def test_actual_wall_localizer(self):
        with tempfile.TemporaryDirectory() as directory:
            directory = Path(directory)
            output = directory / "wall-tests"
            # Separate legacy full-wall fixture; the dock case also runs with
            # the untouched competition configuration (general wall map off).
            legacy = directory / "legacy"
            (legacy / "robot").mkdir(parents=True)
            config = (ROOT / "include/robot/config.hpp").read_text()
            config = config.replace("WALL_GEOMETRY_VALIDATED = false", "WALL_GEOMETRY_VALIDATED = true")
            (legacy / "robot/config.hpp").write_text(config)
            routes = (ROOT / "src/autons.cpp").read_text()
            helpers = []
            for name in ("resetXFromRight", "resetYFromBack", "resetYFromFront", "resetYFromRight"):
                start = routes.index("[[maybe_unused]] bool " + name + "(")
                end = routes.index("\n}", start) + 2
                helpers.append(routes[start:end])
            constants = "\n".join(line for line in routes.splitlines()
                                  if line.startswith(("constexpr float ROUTE_FRAME_Y_OFFSET",
                                                      "constexpr float WALL_RESET_MAX_CORRECTION",
                                                      "constexpr float ROUTE_RESET_MAX_INCIDENCE")))
            (directory / "dock_resets_under_test.inc").write_text(constants + "\n" + "\n".join(helpers))
            for extra_include in ([], ["-I", str(legacy)]):
                subprocess.run([
                    "clang++", "-std=c++20", "-Wall", "-Wextra", "-Werror",
                    "-fsanitize=address,undefined", "-g", *extra_include,
                    "-I", str(directory), "-I", str(ROOT / "tests/wall_fakes"), "-I", str(ROOT / "include"),
                    str(ROOT / "tests/wall_localizer_tests.cpp"),
                    str(ROOT / "src/robot/wall_localizer.cpp"), "-o", str(output),
                ], check=True, cwd=ROOT)
                subprocess.run([str(output)], check=True)

if __name__ == "__main__":
    unittest.main()
