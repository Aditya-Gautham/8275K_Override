"""Actual motion algorithms under deterministic, host-only async scheduling."""
from pathlib import Path
import sys
import tempfile
import unittest

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
from runner import execute as run_simulation

def execute(source, routine, options=None, **kwargs):
    return run_simulation(source, routine, {'robotCollisions':'off', **(options or {})}, **kwargs)

FIXTURE = '''
void asyncTest() {
    chassis.setPose(0,0,0);
    motiontest::asyncMotions(true);
    chassis.moveToPoint(0,48,2500);
    pros::delay(75);
    manualClaw.open();
    cascade_bringup::startMoveToHeight(20);
    chassis.waitUntil(10);
    manualClaw.close();
    chassis.turnToHeading(90,1000);
    chassis.waitUntilDone();
    manualClaw.open();
    motiontest::asyncMotions(false);
    chassis.moveToPoint(12,48,1000);
    manualClaw.close();
}
void lastAsync() {
    chassis.setPose(0,0,0);
    motiontest::asyncMotions(true);
    chassis.moveToPoint(0,12,1500);
}
void waitPastEnd() {
    chassis.setPose(0,0,0);
    motiontest::asyncMotions(true);
    chassis.moveToPoint(0,48,20);
    chassis.waitUntil(99999);
    manualClaw.open();
}
void durationAbort() {
    chassis.setPose(0,0,0);
    motiontest::asyncMotions(true);
    chassis.moveToPoint(0,500,10000);
    pros::delay(2000);
    manualClaw.open();
}
'''


class AsyncHostTests(unittest.TestCase):
    def run_fixture(self, routine, options=None):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / 'async.cpp'
            source.write_text(FIXTURE)
            return execute(source, routine, options, trace_only=True)

    def test_parallel_mechanisms_distance_wait_serial_motions_and_sync_restore(self):
        run = self.run_fixture('asyncTest')
        self.assertTrue(run['complete'])
        first, turn, last = run['motions']
        opened, closed, after_turn, after_sync = [e for e in run['events'] if e['type'] == 'claw']
        self.assertEqual(opened['t'], 75)
        self.assertLess(opened['t'], first['end'])
        self.assertLess(closed['t'], first['end'])
        at_close = next(f for f in run['frames'] if f['t'] == closed['t'])
        self.assertGreater(at_close['y'], 10)
        self.assertGreater(at_close['height'], run['config']['bottomHeightIn'])
        self.assertGreaterEqual(turn['start'], first['end'])
        self.assertLessEqual(turn['start']-first['end'],2) # Same 2 ms route polling as firmware.
        self.assertGreaterEqual(after_turn['t'], turn['end'])
        self.assertEqual(after_sync['t'], last['end'])
        self.assertTrue(all(a['end'] <= b['start'] for a, b in zip(run['motions'], run['motions'][1:])))

    def test_last_motion_finishes_before_route_end(self):
        run = self.run_fixture('lastAsync')
        self.assertTrue(run['complete'])
        route_end = next(e['t'] for e in run['events'] if e['type'] == 'route-end')
        self.assertEqual(route_end, run['motions'][-1]['end'])
        self.assertEqual(run['frames'][-1]['left'], 0)
        self.assertEqual(run['frames'][-1]['right'], 0)

    def test_distance_wait_ends_when_motion_times_out_short(self):
        run = self.run_fixture('waitPastEnd')
        self.assertTrue(run['complete'])
        self.assertEqual(run['motions'][0]['exit'], 'TIMEOUT')
        opened = next(e for e in run['events'] if e['type'] == 'claw')
        self.assertEqual(opened['t'], 20)

    def test_simulation_time_limit_cancels_worker_without_late_commands(self):
        run = self.run_fixture('durationAbort', {'maxSeconds': 1})
        self.assertFalse(run['complete'])
        self.assertTrue(any(e['type'] == 'error' for e in run['events']))
        self.assertFalse(any(e['type'] == 'claw' for e in run['events']))
        self.assertEqual(run['frames'][-1]['left'], 0)
        self.assertEqual(run['frames'][-1]['right'], 0)

    def test_async_timing_does_not_depend_on_wall_clock_scheduling(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / 'async.cpp'
            source.write_text(FIXTURE)
            runs = [execute(source, 'asyncTest', trace_only=True) for _ in range(3)]
        self.assertEqual(runs[0], runs[1])
        self.assertEqual(runs[1], runs[2])


if __name__ == '__main__':
    unittest.main()
