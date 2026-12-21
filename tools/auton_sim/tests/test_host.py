import math
from pathlib import Path
import sys
import tempfile
import unittest

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
from runner import execute as run_simulation, generate, masked, functions, validate
SOURCE = HERE/'examples/sandbox.cpp'

# Legacy motion/mechanism regressions deliberately retain collision-off semantics.
def execute(source, routine, options=None, **kwargs):
    return run_simulation(source, routine, {'robotCollisions': 'off', **(options or {})}, **kwargs)


class HostTests(unittest.TestCase):
    def test_docking_contact_repeated_resets_and_forward_departure(self):
        trace=execute(SOURCE,'dockingCyclesTest',{'preset':'skills'},trace_only=True)
        self.assertTrue(trace['complete'])
        self.assertTrue(trace['config']['dockingEnabled'])
        contacts=[e for e in trace['events'] if e['type']=='dock' and e['state']=='CONTACT']
        departures=[e for e in trace['events'] if e['type']=='dock' and e['state']=='DEPARTED']
        self.assertEqual(len(contacts),3)
        self.assertEqual(len(departures),3)
        for f in trace['frames']:
            self.assertGreaterEqual(f['y'],-11.3001)
            self.assertAlmostEqual(f['x'],f['odomX'],places=3)
            self.assertAlmostEqual(f['y'],f['odomY'],places=3)
            if f['docked']:
                self.assertAlmostEqual(f['x'],58.8,places=3)
                self.assertAlmostEqual(f['y'],-11.3,places=3)
        self.assertGreater(trace['frames'][-1]['y'],-5) # Clearly left the fixture; not a PID accuracy test.

    def test_no_docking_without_contact_and_setting_can_be_disabled(self):
        for routine in ['missedDockTest','shortDockTest','wrongHeadingDockTest']:
            trace=execute(SOURCE,routine,{'preset':'skills'},trace_only=True)
            self.assertFalse(any(f['docked'] for f in trace['frames']))
            self.assertTrue(any(e['state']=='NO_CONTACT' for e in trace['events']))
            reset=next(e for e in trace['events'] if e['type']=='pose-reset')
            f=next(f for f in trace['frames'] if f['t']==reset['t'])
            self.assertGreater(math.hypot(f['x']-f['odomX'],f['y']-f['odomY']),1)
        trace=execute(SOURCE,'dockingCyclesTest',{'preset':'skills','matchloaderDock':False},trace_only=True)
        self.assertFalse(trace['config']['dockingEnabled'])
        self.assertFalse(any(e['type']=='dock' for e in trace['events']))

    def test_midrun_reset_moves_only_odometry_not_physical_robot(self):
        trace=execute(SOURCE,'poseResetTest',trace_only=True)
        self.assertTrue(trace['complete'])
        at_reset=next(f for f in trace['frames'] if f['t']==10)
        self.assertEqual((at_reset['x'],at_reset['y']),(0,0))
        self.assertEqual((at_reset['odomX'],at_reset['odomY']),(30,40))
        self.assertTrue(any(e['type']=='pose-reset' for e in trace['events']))
        for f in trace['frames']:
            if f['t']>=10:
                self.assertAlmostEqual(f['odomX']-f['x'],30,places=3)
                self.assertAlmostEqual(f['odomY']-f['y'],40,places=3)
        self.assertLess(abs(trace['frames'][-1]['x']),.01)
        self.assertGreater(trace['frames'][-1]['y'],10)

    def test_chaining_output_and_handoff_deadline(self):
        trace=execute(SOURCE,'chainingPreviewTest',trace_only=True)
        first,second=trace['motions']
        self.assertEqual(first['exit'],'EARLY_EXIT')
        gap=[f for f in trace['frames'] if first['end']<=f['t']<second['start']]
        self.assertTrue(any(abs(f['left'])>0 for f in gap if f['t']<first['end']+50))
        self.assertTrue(all(f['left']==f['right']==0 for f in gap if f['t']>=first['end']+55))
        end=[f for f in trace['frames'] if f['t']==second['end']][-1]
        self.assertEqual(end['left'],0)
        self.assertEqual(end['right'],0)

    def test_comments_and_nested_blocks(self):
        text = '/* void fake() {} */\nvoid test() { for(int i=0;i<2;i++){foo();} /* } */ }'
        self.assertEqual(list(functions(text)), ['test'])
        self.assertEqual(masked(text).count('\n'), text.count('\n'))
        code = generate(SOURCE, 'loopsAndHook')
        self.assertIn('for(int i=0;i<2;i++)', code)
        self.assertIn('motiontest::whenWithin', code)
        self.assertNotIn('#include "main.h"', code)

    def test_options(self):
        self.assertEqual(validate({})['gripOffsetZ'],-2.75)
        self.assertEqual(validate({'gripOffsetZ':0})['gripOffsetZ'],0)
        self.assertEqual(validate({})['interactionMode'],'nearest-combo')
        self.assertEqual(validate({})['firstGoalStartingPins'],4)
        self.assertEqual(validate({'preset':'match'})['firstGoalStartingPins'],4)
        self.assertEqual(validate({'preset':'skills'})['firstGoalStartingPins'],0)
        self.assertEqual(validate({'preset':'skills','firstGoalStartingPins':2})['firstGoalStartingPins'],2)
        self.assertEqual(validate({})['preload'],'none')
        self.assertEqual(validate({})['fieldRotationDeg'],0)
        self.assertEqual(validate({})['firstGoalId'],'R-W')
        self.assertFalse(validate({})['matchloaderDock'])
        self.assertEqual(validate({})['robotCollisions'],'off')
        self.assertTrue(validate({'preset':'skills'})['matchloaderDock'])
        self.assertFalse(validate({'preset':'skills','robotCollisions':'fixed'})['matchloaderDock'])
        self.assertTrue(validate({'preset':'skills','robotCollisions':'off'})['matchloaderDock'])
        for preset, rotation in [('skills',90), ('match',0), ('sandbox',0)]:
            self.assertEqual(validate({'preset':preset})['fieldRotationDeg'],rotation)
            for override in (0,90,180,270):
                self.assertEqual(validate({'preset':preset,'fieldRotationDeg':override})['fieldRotationDeg'],override)
        for bad in [{'driveScale': math.nan}, {'driveResponseMs': -1}, {'preset':'bad'}, {'runHardware':True},
                    {'interactionMode':'bad'}, {'scoreRadius':0}, {'scoreRadius':25},
                    {'firstGoalId':'missing'}, {'firstGoalStartingPins':-1},
                    {'firstGoalStartingPins':4.5}, {'firstGoalStartingPins':True},
                    {'fieldRotationDeg':45}, {'fieldRotationDeg':True}, {'perimeter':'bad'},
                    {'matchloaderDock':'yes'}, {'dockX':math.nan}, {'dockY':-200}]:
            with self.assertRaises(ValueError): validate(bad)

    def test_every_claw_call_is_recorded_even_without_state_edges(self):
        trace=execute(SOURCE,'repeatedClawCalls',trace_only=True)
        calls=[e for e in trace['events'] if e['type']=='claw']
        self.assertEqual([e['state'] for e in calls],['CLOSED','CLOSED','OPEN','OPEN'])
        self.assertTrue(all(e['t']==0 for e in calls))
        self.assertTrue(trace['config']['initialClawClosed'])
        self.assertFalse(trace['frames'][0]['clawClosed'])

    def test_intake_retry_restarts_simulated_confirmation(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / 'retry.cpp'
            source.write_text('''void retryIntake() {
                superstructure.claw().intake();
                pros::delay(160);
                if (!superstructure.claw().autonomousCaptureConfirmed()) return;
                superstructure.claw().intake();
                if (superstructure.claw().autonomousCaptureConfirmed()) return;
                pros::delay(150);
                if (superstructure.claw().autonomousCaptureConfirmed()) return;
                pros::delay(10);
                if (!superstructure.claw().autonomousCaptureConfirmed()) return;
                superstructure.claw().stop();
            }''', encoding='utf-8')
            trace = execute(source, 'retryIntake', trace_only=True)
        self.assertTrue(trace['complete'], trace['events'])
        confirmations = [e['t'] for e in trace['events'] if e['type'] == 'claw-current']
        self.assertEqual(confirmations, [160, 320])
        self.assertTrue(any(e['type'] == 'claw-stop' for e in trace['events']))

    def test_motion_and_lift_concurrency(self):
        trace=execute(SOURCE,'sequenceTest',{'routeOffsetY':0},trace_only=True)
        self.assertTrue(trace['complete'])
        self.assertEqual([m['kind'] for m in trace['motions']],['POINT','TURN','POINT','SWING'])
        first=trace['motions'][0]
        rows=[f for f in trace['frames'] if first['start']<f['t']<first['end']]
        self.assertTrue(any(f['height']>5 and f['y']>5 for f in rows))
        self.assertTrue(all(math.isfinite(f[k]) for f in trace['frames'] for k in ['x','y','heading','height']))
        self.assertTrue(all(b['t']-a['t']==5 for a,b in zip(trace['frames'],trace['frames'][1:])))
        # Correct reverse direction and clockwise heading convention.
        second=trace['motions'][2]
        end=next(f for f in trace['frames'] if f['t']==second['end'])
        self.assertLess(end['x'],-20)
        self.assertGreater(end['y'],20)

    def test_latest_pending_lift_target_replaces_old(self):
        trace=execute(SOURCE,'busyLift',trace_only=True)
        self.assertEqual(len([e for e in trace['events'] if e['type']=='lift-start']),2)
        self.assertTrue(any(e['state']=='REPLACED' for e in trace['events']))
        self.assertFalse(any(e['state']=='REJECTED' for e in trace['events']))
        self.assertEqual(trace['frames'][-1]['targetHeight'],6)

    def test_running_lift_replacement_has_fresh_limits_and_timeout(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / 'replacement.cpp'
            source.write_text('''void replacementTest() {
                chassis.setPose(0,0,0);
                cascade_bringup::moveToHeight(40,300, {.minVoltage=4,.maxVoltage=4});
                pros::delay(200);
                cascade_bringup::moveToHeight(0,500, {.minVoltage=2,.maxVoltage=2});
                pros::delay(100);
                cascade_bringup::moveToHeight(99,500, {.minVoltage=7,.maxVoltage=6});
                pros::delay(500);
                cascade_bringup::stop();
                cascade_bringup::moveToHeight(20,500, {.minVoltage=3,.maxVoltage=3});
                pros::delay(100);
                cascade_bringup::stop();
            }''')
            trace=execute(source,'replacementTest',trace_only=True)
        self.assertTrue(trace['complete'])
        frames={f['t']: f for f in trace['frames']}
        self.assertEqual(frames[100]['liftMv'],4000)
        self.assertEqual(frames[210]['liftMv'],-2000) # Reverse on next lift tick.
        self.assertEqual(frames[400]['targetHeight'],0) # Invalid request did not replace it.
        self.assertEqual(frames[400]['liftMv'],-2000) # Old 300 ms timeout did not end it.
        self.assertEqual(frames[700]['liftState'],'RETURNING')
        self.assertEqual(frames[710]['liftState'],'TIMEOUT') # 500 ms from the new controller start.
        self.assertEqual(frames[710]['liftMv'],0) # Stops override the positive minimum.
        self.assertEqual(frames[850]['liftMv'],3000) # A request after stop still runs.
        self.assertEqual(frames[910]['liftMv'],0)
        self.assertEqual(len([e for e in trace['events'] if e['state']=='REPLACED']),1)
        self.assertEqual(len([e for e in trace['events'] if e['state']=='REJECTED']),1)

    def test_unsupported_keeps_partial_trace(self):
        trace=execute(SOURCE,'unsupportedDemo',trace_only=True)
        self.assertFalse(trace['complete'])
        self.assertEqual(len(trace['motions']),1)
        self.assertTrue(any('wallReset' in e['text'] for e in trace['events'] if e['type']=='error'))
        self.assertTrue(all(m['target'][0]!=100 for m in trace['motions']))

    def test_loops_hooks_and_source_lines(self):
        trace=execute(SOURCE,'loopsAndHook',trace_only=True)
        self.assertEqual(len(trace['motions']),4)
        self.assertEqual(len([e for e in trace['events'] if e['type']=='claw' and e['state']=='CLOSED']),2)
        for m in trace['motions']:
            self.assertIn('chassis.moveToPoint', trace['source'].splitlines()[m['line']-1])

    def test_repeatable_ideal_trace(self):
        a=execute(SOURCE,'busyLift',trace_only=True)
        b=execute(SOURCE,'busyLift',trace_only=True)
        self.assertEqual(a,b)


if __name__=='__main__': unittest.main()
