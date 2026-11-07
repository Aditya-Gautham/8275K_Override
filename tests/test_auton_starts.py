"""The aligner's start-pose table must match startPose() in each routine."""
from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[1]


class AutonStartsTests(unittest.TestCase):
    def test_table_matches_routes(self):
        header = (ROOT / "include/robot/auton_starts.hpp").read_text()
        rows = re.findall(r'\{"([^"]+)",\s*([-\d.]+),\s*([-\d.]+),\s*([-\d.]+)\}', header)
        self.assertGreaterEqual(len(rows), 3)
        routes = (ROOT / "src/autons.cpp").read_text()
        registry = routes.split("const AutonRoutine AUTON_LIST[] = {", 1)[1].split("};", 1)[0]
        names = dict(re.findall(r'^\s*\{"([^"]+)",\s*(\w+)', registry, re.M))
        for name, x, y, heading in rows:
            self.assertIn(name, names, f"{name} is not in AUTON_LIST")
            body = routes.split(f"void {names[name]}() {{", 1)[1].split("\n}\n", 1)[0]
            call = re.search(r"startPose\(([-\d.]+),\s*([-\d.]+),\s*([-\d.]+)\)", body)
            self.assertIsNotNone(call, f"{name} has no startPose()")
            self.assertEqual([float(v) for v in call.groups()], [float(x), float(y), float(heading)],
                             f"{name}: auton_starts.hpp differs from startPose() in src/autons.cpp")


if __name__ == "__main__":
    unittest.main()
