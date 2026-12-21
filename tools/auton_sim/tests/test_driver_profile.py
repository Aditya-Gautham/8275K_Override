"""Check the exported browser profile against the team's driver controls."""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from driver_profile import build_profile

L1, L2, B, R1, R2 = 1, 2, 4, 8, 16


class DriverProfileTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.profile = build_profile()
        cls.table = cls.profile["transitions"]

    def commands(self, masks):
        state = 0
        for mask in masks:
            state, up, down, home, claw = self.table[state][mask]
            yield up, down, home, claw

    def test_every_generated_state_is_reachable_and_complete(self):
        reachable = {0}
        for index, row in enumerate(self.table):
            self.assertIn(index, reachable)
            self.assertEqual(len(row), 32)
            for mask, (next_state, up, down, home, claw) in enumerate(row):
                reachable.add(next_state)
                self.assertEqual((up, down), (int(bool(mask & L1)), int(bool(mask & L2))))
                self.assertIn(home, (0, 1))
                self.assertIn(claw, (-1, 0, 1))
        self.assertEqual(reachable, set(range(len(self.table))))

    def test_entry_needs_release_then_b_pulses_once(self):
        masks = [B | R1 | R2, B | R1 | R2, 0, B, B, 0, B | L1 | L2]
        actions = list(self.commands(masks))
        self.assertEqual([a[2] for a in actions], [0, 0, 0, 1, 0, 0, 1])
        self.assertTrue(all(a[3] == 0 for a in actions))
        self.assertEqual(actions[-1][:2], (1, 1))

    def test_r1_latches_r2_overrides_and_queued_r1_does_not_restart(self):
        masks = [0, R1, R1, 0, R1, 0, R1, R1 | R2, R2, R1, R1, 0, R1]
        actions = [a[3] for a in self.commands(masks)]
        self.assertEqual(actions[:9], [0, 1, 1, 1, 0, 0, 1, -1, -1])
        # The browser applies the R2 timeout using outtakeMs; this table has no clock.
        self.assertEqual(self.profile["outtakeMs"], 1000)

    def test_signed_stick_lookup_and_current_expo(self):
        for key in ("throttle", "turn"):
            values = self.profile[key]
            self.assertEqual(len(values), 255)
            self.assertEqual(values, sorted(values))
            self.assertEqual(values, [-v for v in reversed(values)])
            self.assertEqual(values[117:138], [0] * 21)
            self.assertEqual([values[127 + raw] for raw in (11, 64, 127)], [10, 26, 127])

    def test_active_mechanism_and_geometry_configuration(self):
        self.assertEqual({k: v for k, v in self.profile.items() if k not in ("transitions", "throttle", "turn")},
                         dict(manualMv=12000, downMv=11000, seatMv=8000, seatMs=200, timeoutMs=5000,
                              outtakeMs=1000,
                              config=dict(wheelDiameterIn=2.75, wheelRpm=450, trackWidthIn=10.75,
                                          bottomHeightIn=6)))


if __name__ == "__main__":
    unittest.main()
