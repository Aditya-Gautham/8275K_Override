"""Firmware assets and opt-in route wiring; dynamics are checked in the simulator."""
import math
from pathlib import Path
import re
import subprocess
import sys
import unittest


ROOT = Path(__file__).resolve().parents[1]
ASSETS = ("depart", "score", "return")


class SkillsPursuitTests(unittest.TestCase):
    def test_authored_assets_parse_and_match_generator(self):
        subprocess.run([sys.executable, "tools/auton_sim/skills_pursuit_paths.py"], cwd=ROOT, check=True)
        for leg in ASSETS:
            with self.subTest(leg=leg):
                subprocess.run([sys.executable, "tools/import_jerry_path.py",
                                f"static/skills_pursuit_{leg}.txt", "--check"], cwd=ROOT, check=True)

    def test_stretch_is_registered_and_chains_clearance_into_pursuit(self):
        source = (ROOT / "src/autons.cpp").read_text()
        route = source.split("void skillsPursuit() {", 1)[1].split("\n}\n", 1)[0]
        self.assertIn("if (!motiontest::allowed()) return;", route)
        self.assertIn("trip < 5", route)
        opening, cycle = route.split("for (int trip = 0;", 1)
        self.assertEqual(opening.count("chassis.turnToHeading("), 1)
        self.assertIn("chassis.moveToPoint(57.8, 0,", opening)
        self.assertNotIn("chassis.turnToHeading(", cycle)
        self.assertEqual(cycle.count("chassis.moveToPoint("), 2)
        self.assertRegex(cycle, r"chainNextMotion\(\);\s+chassis\.moveToPoint\(dock\.x,")
        self.assertEqual(re.findall(r"chassis\.follow\(skills_pursuit_(\w+)_txt", route), list(ASSETS))
        for leg in ASSETS:
            self.assertIn(f"ASSET(skills_pursuit_{leg}_txt);", source)
        self.assertIn('{"Skills Pursuit", skillsPursuit}', source)
        competition = (ROOT / "include/robot/competition.hpp").read_text()
        self.assertNotIn('DRIVER_SKILLS_AUTON = "Skills Pursuit"', competition)

    def test_route_only_aborts_for_run_lifecycle(self):
        source = (ROOT / "src/autons.cpp").read_text()
        route = source.split("void skillsPursuit() {", 1)[1].split("\n}\n", 1)[0]
        self.assertEqual(route.count("cascade.waitForHeight();"), 3)
        aborts = [line.strip() for line in route.splitlines() if "return;" in line]
        self.assertTrue(aborts)
        for line in aborts:
            self.assertRegex(line, r"^if \(!(?:(?:motiontest::allowed\(\))|(?:waitAuton\(\d+\)))\) return;$")

    def test_arc_hands_off_short_of_the_scoring_line_heading(self):
        def points(leg):
            return [tuple(map(float, line.split(","))) for line in
                    (ROOT / f"static/skills_pursuit_{leg}.txt").read_text().splitlines()[:-1]]

        depart, score = points("depart"), points("score")
        self.assertEqual(depart[-2][:2], score[0][:2])
        self.assertEqual(depart[-2][2], 0)
        along_arc = [tip - base for tip, base in zip(depart[-1][:2], depart[-2][:2])]
        toward_goal = [tip - base for tip, base in zip(score[-2][:2], score[0][:2])]
        angle = abs(math.degrees(math.remainder(
            math.atan2(*along_arc) - math.atan2(*toward_goal) + math.pi, math.tau)))
        self.assertGreater(angle, 8)
        self.assertLess(angle, 16)
        self.assertLess(sum(math.dist(a[:2], b[:2]) for a, b in zip(depart[:-2], depart[1:-1])), 10)


if __name__ == "__main__":
    unittest.main()
