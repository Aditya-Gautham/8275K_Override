"""Nested auton calls share one host world and preserve async/sync handoffs."""
from pathlib import Path
import sys
import tempfile
import unittest

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
from runner import ROOT, execute, generate, routines


# Definitions deliberately follow their callers, as they can in autons.cpp
# using autons.h. Helpers with arguments/bool returns are not selectable routes.
FIXTURE = '''
void combinedSkills() {
    if (!runOpener()) return;
    manualClaw.open();
    chassis.driveStraight(6,1200);
    manualClaw.close();
}
bool runOpener() {
    if (!motiontest::allowed()) return false;
    opener(24);
    const bool finished = motiontest::waitForScriptMotions();
    motiontest::asyncMotions(false);
    return finished && motiontest::allowed();
}
void opener(float distance) {
    startPose(0,0,0);
    motiontest::asyncMotions(true);
    // Timeout intentionally short: handoff must use actual, not target pose.
    chassis.moveToPoint(0,distance,80,{.maxSpeed=60});
    pros::delay(20);
}
bool skipOpener() { return false; }
void skippedSkills() {
    startPose(0,0,0);
    if (!skipOpener()) return;
    chassis.moveToPoint(0,100,1000);
    manualClaw.open();
}
'''


class FunctionCallTests(unittest.TestCase):
    def fixture(self, routine):
        with tempfile.TemporaryDirectory(prefix='auton-call-test-') as directory:
            source = Path(directory) / 'calls.cpp'
            source.write_text(FIXTURE)
            return execute(source, routine, {'robotCollisions': 'off'}, trace_only=True)

    def test_extracts_transitive_helpers_and_preserves_bool_and_arguments(self):
        with tempfile.TemporaryDirectory(prefix='auton-call-test-') as directory:
            source = Path(directory) / 'calls.cpp'
            source.write_text(FIXTURE)
            self.assertEqual(routines(source), ['combinedSkills', 'skippedSkills'])
            generated = generate(source, 'combinedSkills')
        self.assertIn('bool runOpener();', generated)
        self.assertIn('void opener(float distance);', generated)
        self.assertIn('opener(24);', generated)
        self.assertIn('if (!runOpener()) return;', generated)
        self.assertNotIn('skipOpener', generated)

    def test_async_opener_finishes_before_sync_relative_move_without_pose_reset(self):
        trace = self.fixture('combinedSkills')
        self.assertTrue(trace['complete'])
        self.assertEqual(len(trace['motions']), 2)
        first, second = trace['motions']
        self.assertEqual(first['exit'], 'TIMEOUT')
        opened, closed = [e for e in trace['events'] if e['type'] == 'claw']
        self.assertEqual(opened['t'], first['end'])
        self.assertGreaterEqual(second['start'], first['end'])
        self.assertEqual(closed['t'], second['end'])  # Sync restored, not just queued.
        self.assertEqual(len([e for e in trace['events'] if e['type'] == 'pose']), 1)
        self.assertFalse(any(e['type'] == 'pose-reset' for e in trace['events']))
        handoff = next(f for f in trace['frames'] if f['t'] == second['start'])
        self.assertLess(handoff['odomY'], 24 - 1)
        self.assertAlmostEqual(second['target'][1], handoff['odomY'] + 6, places=3)
        self.assertEqual(trace['frames'][-1]['left'], 0)
        self.assertEqual(trace['frames'][-1]['right'], 0)

    def test_false_helper_result_does_not_execute_remaining_calls(self):
        trace = self.fixture('skippedSkills')
        self.assertTrue(trace['complete'])
        self.assertEqual(trace['motions'], [])
        self.assertFalse(any(e['type'] == 'claw' for e in trace['events']))

    def test_current_skills_uses_alliance_goal_start_and_switch_return(self):
        source = ROOT / 'src/autons.cpp'
        options = {'preset': 'skills'}  # The normal launcher must work without an override.
        combined = execute(source, 'progSkills', options, trace_only=True)
        self.assertTrue(combined['complete'])
        self.assertEqual(combined['settings']['robotCollisions'], 'off')
        first = combined['frames'][0]
        self.assertEqual((first['x'], first['y'], first['heading']), (33.5, 0, 90))
        self.assertEqual(combined['motions'][0]['target'][:2], [58.5, 0])
        self.assertEqual(len([e for e in combined['events'] if e['type'] == 'pose']), 1)
        self.assertFalse(any(e['type'] == 'pose-reset' for e in combined['events']))
        returns = [e for e in combined['events'] if e['type'] == 'lift-start' and 'simulated switch' in e['text']]
        self.assertEqual(len(returns), 6)
        opened = {e['t'] for e in combined['events'] if e['type'] == 'claw' and e['state'] == 'OPEN'}
        self.assertTrue(all(e['t'] in opened for e in returns))
        # Source navigation remains inside each called function, not on the
        # top-level call line. No copied/flattened path can silently go stale.
        lines = combined['source'].splitlines()
        for motion in combined['motions']:
            self.assertIn('chassis.', lines[motion['line'] - 1])


if __name__ == '__main__':
    unittest.main()
