"""Actual C++ controllers + persistent Rapier, not a post-processed trajectory."""
import math
from pathlib import Path
import sys
import unittest

HERE=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(HERE))
from runner import execute,validate
SOURCE=HERE/'examples/collision_checks.cpp'
OPTIONS={'robotCollisions':'fixed','preset':'sandbox','routeOffsetY':0,'matchloaderDock':False}

class CollisionHostTests(unittest.TestCase):
    def test_unobstructed_actual_controllers_match_collision_off(self):
        off=execute(SOURCE,'freeMotionComparison',{**OPTIONS,'robotCollisions':'off'},trace_only=True)
        fixed=execute(SOURCE,'freeMotionComparison',OPTIONS,trace_only=True)
        self.assertTrue(fixed['complete'],fixed['events'][-5:])
        self.assertEqual([(m['kind'],m['exit'],m['end']) for m in off['motions']],
                         [(m['kind'],m['exit'],m['end']) for m in fixed['motions']])
        self.assertEqual(len(off['frames']),len(fixed['frames']))
        self.assertTrue({'POINT','TURN','SWING','PATH'} <= {m['kind'] for m in fixed['motions']})
        for a,b in zip(off['frames'],fixed['frames']):
            self.assertEqual(a['t'],b['t']);self.assertFalse(b['contacts'])
            self.assertLess(math.hypot(a['x']-b['x'],a['y']-b['y']),.1)
            self.assertLess(abs(a['heading']-b['heading']),.5)

    def test_blocked_move_times_out_normal_exit_and_reverse_works(self):
        r=execute(SOURCE,'blockedWall',OPTIONS)
        self.assertTrue(r['complete'],r['events'][-5:])
        self.assertEqual(r['motions'][0]['exit'],'TIMEOUT')
        self.assertEqual(r['motions'][0]['end'],1500)
        self.assertNotEqual(r['motions'][1]['exit'],'TIMEOUT')
        self.assertTrue(any(e['type']=='collision' for e in r['events']))
        self.assertTrue(any(w['code']=='CONTACT_TIMEOUT' for w in r['warnings']))
        self.assertFalse(r['config']['dockingEnabled'])
        for f in r['frames']:
            self.assertLess(f['x'],70.25)
            self.assertAlmostEqual(f['x'],f['odomX'],places=3)
            self.assertAlmostEqual(f['y'],f['odomY'],places=3)
            self.assertLess(f['maxPenetrationIn'],.1)
        self.assertLess(r['frames'][-1]['x'],47)

    def test_pose_reset_changes_estimate_not_body_and_retains_heading_bias(self):
        r=execute(SOURCE,'resetWhileBlocked',OPTIONS,trace_only=True)
        self.assertTrue(r['complete'],r['events'][-5:])
        before=[f for f in r['frames'] if f['t']<1000][-1]
        after=next(f for f in r['frames'] if f['t']==1000)
        self.assertLess(math.hypot(before['x']-after['x'],before['y']-after['y']),.1)
        self.assertAlmostEqual(after['odomX']-after['x'],-20,places=3)
        self.assertAlmostEqual(after['odomY']-after['y'],10,places=3)
        self.assertAlmostEqual(after['odomHeading']-after['heading'],90,places=3)
        end=r['frames'][-1];dx=end['x']-after['x'];dy=end['y']-after['y']
        self.assertAlmostEqual(end['odomX']-after['odomX'],dy,delta=.01)
        self.assertAlmostEqual(end['odomY']-after['odomY'],-dx,delta=.01)

    def test_invalid_start_fails_explicitly_without_relocation(self):
        r=execute(SOURCE,'invalidCollisionStart',OPTIONS,trace_only=True)
        self.assertFalse(r['complete'])
        self.assertTrue(any('Invalid starting overlap:' in e['text'] and 'wall-X-1' in e['text'] for e in r['events']))
        self.assertTrue(all(f['x']==69 and f['y']==0 for f in r['frames']))
        self.assertEqual(r['frames'][-1]['left'],0)
        self.assertEqual(r['frames'][-1]['right'],0)

    def test_default_and_guide_exclusion(self):
        self.assertEqual(validate({})['robotCollisions'],'off')
        self.assertEqual(validate({'robotCollisions':'fixed'})['robotCollisions'],'fixed')
        self.assertFalse(validate({'robotCollisions':'fixed','matchloaderDock':True})['matchloaderDock'])
        self.assertTrue(validate({'robotCollisions':'off','matchloaderDock':True})['matchloaderDock'])
        with self.assertRaises(ValueError):validate({'robotCollisions':'maybe'})

if __name__=='__main__':unittest.main()
