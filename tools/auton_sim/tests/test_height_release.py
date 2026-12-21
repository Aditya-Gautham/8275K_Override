"""Scoring descent logic with ideal simulated height, not physical safety evidence."""
from pathlib import Path
import sys
import tempfile
import unittest

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
from runner import execute


class HeightReleaseTests(unittest.TestCase):
    def run_code(self, body, **settings):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / 'height.cpp'
            source.write_text('void heightTest() {' + body + '}')
            return execute(source, 'heightTest', {'robotCollisions':'off', **settings}, trace_only=True)

    def test_switch_return_is_nonblocking_and_seats_at_bottom(self):
        trace = self.run_code('''
            cascade_bringup::moveToHeight(24, 3000, {.minVoltage=12,.maxVoltage=12});
            if (!cascade_bringup::waitForHeight()) throw std::runtime_error("raise failed");
            if (!cascade_bringup::returnToBottom()) throw std::runtime_error("return rejected");
            superstructure.claw().outtake();
            chassis.driveStraight(12, 1200);
            if (!cascade_bringup::waitForHeight()) throw std::runtime_error("return failed");
        ''')
        self.assertTrue(trace['complete'], trace['events'])
        start = next(e for e in trace['events'] if e['type'] == 'lift-start' and 'switch' in e['text'])
        opened = next(e for e in trace['events'] if e['type'] == 'claw' and e['state'] == 'OPEN')
        self.assertEqual(opened['t'], start['t'])
        frames = trace['frames']
        self.assertTrue(any(f['liftMv'] == -11000 and f['left'] != 0 for f in frames))
        seated = [f for f in frames if f['liftMv'] == -8000]
        bottom = trace['config']['bottomHeightIn']
        self.assertTrue(seated)
        self.assertTrue(all(f['height'] == bottom for f in seated))
        end = next(e for e in trace['events'] if e['type'] == 'lift-end' and e['t'] > start['t'])
        self.assertEqual(end['state'], 'COMPLETE')
        self.assertEqual(end['t'] - seated[0]['t'], 200)
        self.assertEqual(frames[-1]['height'], bottom)
        self.assertEqual(frames[-1]['liftMv'], 0)

    def test_switch_return_already_bottom_timeout_and_cancellation(self):
        trace = self.run_code('''
            if (!cascade_bringup::returnToBottom() || !cascade_bringup::waitForHeight())
                throw std::runtime_error("already down must finish");
            cascade_bringup::moveToHeight(24);
            cascade_bringup::waitForHeight();
            cascade_bringup::returnToBottom(20);
            if (cascade_bringup::returnToBottom(0)) throw std::runtime_error("invalid timeout accepted");
            if (cascade_bringup::waitForHeight()) throw std::runtime_error("timeout reported success");
            cascade_bringup::returnToBottom();
            pros::delay(20);
            cascade_bringup::stop();
            if (cascade_bringup::waitForHeight()) throw std::runtime_error("cancel reported success");
            cascade_bringup::returnToBottom(); // Still pending when the route ends.
        ''')
        self.assertTrue(trace['complete'], trace['events'])
        first = next(e for e in trace['events'] if e['type'] == 'lift-end')
        self.assertEqual(first['state'], 'COMPLETE')
        self.assertTrue(all(f['liftMv'] == 0 for f in trace['frames'] if f['t'] <= first['t']))
        self.assertTrue(any(e['type'] == 'lift-end' and e['state'] == 'TIMEOUT' for e in trace['events']))
        route_end = next(e['t'] for e in trace['events'] if e['type'] == 'route-end')
        self.assertTrue(all(f['liftMv'] == 0 for f in trace['frames'] if f['t'] > route_end))
        self.assertFalse(any(e['type'] == 'claw' for e in trace['events']))

    def test_reduced_voltage_returns_do_not_change_the_next_standard_return(self):
        trace = self.run_code('''
            for (int i = 0; i < 4; ++i) {
                cascade_bringup::moveToHeight(20, 3000);
                if (!cascade_bringup::waitForHeight()) throw std::runtime_error("raise failed");
                if (i == 0) cascade_bringup::returnToBottom4V();
                else if (i == 1) cascade_bringup::returnToBottom6V();
                else if (i == 2) cascade_bringup::returnToBottom8V(5000);
                else cascade_bringup::returnToBottom();
                if (!cascade_bringup::waitForHeight()) throw std::runtime_error("return failed");
            }
        ''')
        self.assertTrue(trace['complete'], trace['events'])
        returns = [e for e in trace['events'] if e['type'] == 'lift-start' and 'simulated switch' in e['text']]
        self.assertEqual(len(returns), 4)
        starts = [e['t'] for e in returns] + [float('inf')]
        for start, end, expected in zip(starts, starts[1:], ({-4000}, {-6000}, {-8000}, {-11000, -8000})):
            powered = {f['liftMv'] for f in trace['frames'] if start <= f['t'] < end and f['liftMv'] < 0}
            self.assertEqual(powered, expected)
        self.assertEqual(trace['frames'][-1]['height'], trace['config']['bottomHeightIn'])

    def test_video_scale_lift_strokes_and_overrides(self):
        # Compare ~29 inches of travel with the long powered strokes in IMG_1988/89.
        body = '''
            if (cascade_bringup::moveToHeight(35, 3000, {.minVoltage=12,.maxVoltage=12})) cascade_bringup::waitForHeight();
            pros::delay(100);
            if (cascade_bringup::moveToHeight(6, 3000, {.minVoltage=12,.maxVoltage=12})) cascade_bringup::waitForHeight();
            pros::delay(100);
        '''
        def strokes(trace):
            self.assertTrue(trace['complete'])
            frames = trace['frames']
            powered = [[f for f in frames if f['liftMv'] == mv] for mv in (12000, -12000)]
            for rows in powered:
                self.assertTrue(rows)
                # The first 50 ms of motion should be slower than mid-stroke.
                self.assertLess(abs(rows[10]['height']-rows[0]['height']),
                                abs(rows[50]['height']-rows[40]['height']))
            self.assertAlmostEqual(frames[-1]['height'], 6, delta=.5)
            self.assertEqual(frames[-1]['height'], frames[-10]['height'])
            return [len(rows)*5 for rows in powered]
        up, down = strokes(self.run_code(body))
        self.assertAlmostEqual(up, 720, delta=50)
        self.assertAlmostEqual(down, 420, delta=50)
        slower_up, same_down = strokes(self.run_code(body, liftUpIps=24))
        self.assertGreater(slower_up, up+450)
        self.assertAlmostEqual(same_down, down, delta=10)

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
