"""Scoring descent logic with ideal simulated height, not physical safety evidence."""
from pathlib import Path
import sys
import tempfile
import unittest

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
from runner import execute


class HeightReleaseTests(unittest.TestCase):
    def run_code(self, body):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / 'height.cpp'
            source.write_text('void heightTest() {' + body + '}')
            return execute(source, 'heightTest', {'robotCollisions':'off'}, trace_only=True)

    def test_coarse_6v_release_while_lowering_and_quick_2v_floor(self):
        trace = self.run_code('''
            if (cascade_bringup::moveToHeight(28, 3000, {.minVoltage=12,.maxVoltage=12})) cascade_bringup::waitForHeight();
            manualClaw.close();
            cascade_bringup::startLowerToBottom(5000, {.openClawBelowIn=20});
            if (!cascade_bringup::waitForClawRelease()) throw std::runtime_error("missing release");
            chassis.driveStraight(8, 1000);
            if (!cascade_bringup::waitForHeight()) throw std::runtime_error("missing bottom");
            manualClaw.close();
            pros::delay(100);
        ''')
        self.assertTrue(trace['complete'], trace['events'])
        releases = [e for e in trace['events'] if e['type'] == 'lift-release']
        self.assertEqual([e['state'] for e in releases], ['OPEN COMMANDED'])
        opened = releases[0]['t']
        at_open = next(f for f in trace['frames'] if f['t'] == opened)
        self.assertLess(at_open['height'], 20)
        self.assertEqual(at_open['liftMv'], -6000)
        bottom = trace['config']['bottomHeightIn']
        self.assertGreater(at_open['height'], bottom + 5)
        moving = [f for f in trace['frames'] if f['t'] >= opened and f['liftMv'] < 0]
        self.assertTrue(any(f['height'] <= bottom + 5 and f['liftMv'] == -2000 for f in moving))
        self.assertTrue(any(f['left'] != 0 and f['liftMv'] < 0 for f in moving))
        self.assertAlmostEqual(trace['frames'][-1]['height'], bottom, delta=.5)
        self.assertEqual(trace['frames'][-1]['liftMv'], 0)
        self.assertTrue(trace['frames'][-1]['clawClosed'])

    def test_manual_supersession_timeout_replacement_and_invalid_threshold(self):
        trace = self.run_code('''
            if (cascade_bringup::moveToHeight(25, 3000, {.minVoltage=12,.maxVoltage=12})) cascade_bringup::waitForHeight();
            cascade_bringup::startLowerToBottom(5000, {.openClawBelowIn=10});
            manualClaw.close();
            if (cascade_bringup::waitForClawRelease()) throw std::runtime_error("manual override lost");
            pros::delay(500);
            cascade_bringup::stop();
            if (cascade_bringup::moveToHeight(25, 3000, {.minVoltage=12,.maxVoltage=12})) cascade_bringup::waitForHeight();
            cascade_bringup::startLowerToBottom(20, {.openClawBelowIn=10});
            if (cascade_bringup::waitForClawRelease()) throw std::runtime_error("timeout opened");
            cascade_bringup::startLowerToBottom(5000, {.openClawBelowIn=10});
            if (cascade_bringup::startLowerToBottom(5000, {.openClawBelowIn=4}))
                throw std::runtime_error("unreachable accepted");
            if (cascade_bringup::clawReleaseStatus() != cascade_bringup::ReleaseStatus::Pending)
                throw std::runtime_error("invalid request replaced valid request");
            cascade_bringup::moveToHeight(24, 1000);
            pros::delay(500);
            cascade_bringup::startLowerToBottom(5000, {.openClawBelowIn=10});
            cascade_bringup::stop();
            pros::delay(500);
        ''')
        self.assertTrue(trace['complete'], trace['events'])
        outcomes = [e['state'] for e in trace['events'] if e['type'] == 'lift-release']
        self.assertEqual(outcomes, ['SUPERSEDED', 'TIMEOUT', 'SUPERSEDED', 'CANCELLED'])
        self.assertFalse(any(e['type'] == 'claw' and e['state'] == 'OPEN' for e in trace['events']))

    def test_route_end_cancels_pending_release_and_already_below_never_raises(self):
        trace = self.run_code('''
            cascade_bringup::moveToHeight(2, 3000, {.minVoltage=6,.maxVoltage=6});
            cascade_bringup::waitForHeight();
            cascade_bringup::startLowerToBottom(5000, {.openClawBelowIn=10});
            if (!cascade_bringup::waitForClawRelease()) throw std::runtime_error("immediate release missing");
            cascade_bringup::waitForHeight();
            if (cascade_bringup::moveToHeight(25, 3000, {.minVoltage=12,.maxVoltage=12})) cascade_bringup::waitForHeight();
            manualClaw.close();
            cascade_bringup::startLowerToBottom(5000, {.openClawBelowIn=10});
        ''')
        self.assertTrue(trace['complete'], trace['events'])
        outcomes = [e['state'] for e in trace['events'] if e['type'] == 'lift-release']
        self.assertEqual(outcomes, ['OPEN COMMANDED', 'CANCELLED'])
        immediate = next(f for f in trace['frames'] if f['clawRelease'] == 'OPEN COMMANDED')
        self.assertLess(immediate['height'], trace['config']['bottomHeightIn'])
        self.assertEqual(immediate['liftMv'], 0)
        self.assertTrue(trace['frames'][-1]['clawClosed'])
        self.assertEqual(trace['frames'][-1]['liftMv'], 0)


if __name__ == '__main__':
    unittest.main()
