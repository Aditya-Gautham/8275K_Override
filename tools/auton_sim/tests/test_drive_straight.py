"""Straight-line simulation acceptance, not measured robot performance."""
from pathlib import Path
import sys
import unittest

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
from runner import execute
from validate_drive_straight import CASES, FIXTURES, GATES, measure, straight_motions


class StraightDriveTests(unittest.TestCase):
    def test_real_controller_stays_straight_forward_reverse_and_after_turn(self):
        for name, distance in CASES.items():
            with self.subTest(routine=name):
                trace = execute(FIXTURES, name, {"preset": "sandbox", "matchloaderDock": False,
                                                "routeOffsetY": 0, "robotCollisions":"off"}, trace_only=True)
                self.assertTrue(trace["complete"])
                self.assertFalse(trace["config"]["dockingEnabled"])
                motions = straight_motions(trace)
                self.assertEqual(len(motions), 1)
                result = measure(trace, motions[0], distance)
                self.assertTrue(result["correct_direction"], result)
                self.assertIn(result["exit"], ("SMALL_SETTLE", "LARGE_SETTLE", "EARLY_EXIT"))
                self.assertLessEqual(result["max_heading_excursion_deg"], GATES["max_heading_excursion_deg"])
                self.assertLessEqual(result["max_cross_track_in"], GATES["max_cross_track_in"])
                self.assertTrue(result["straightness_pass"])
                self.assertEqual(trace["frames"][-1]["left"], 0)
                self.assertEqual(trace["frames"][-1]["right"], 0)


if __name__ == "__main__":
    unittest.main()
