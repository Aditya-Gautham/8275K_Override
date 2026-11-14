"""Skills-frame import checks; no pose reset or robot movement."""
import importlib.util
from pathlib import Path
import re
import unittest

ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('jerry_import',ROOT/'tools/import_jerry_path.py')
importer=importlib.util.module_from_spec(spec)
spec.loader.exec_module(importer)

def samples(path):
    text=path.read_text().split('endData',1)[0]
    return [tuple(map(float,row.split(','))) for row in text.splitlines() if row.strip()]

class SkillsPursuitTests(unittest.TestCase):
    def test_all_points_rotate_and_translate_without_changing_speed(self):
        # Retain the supplied Jerry export independently of the standalone benchmark.
        original=samples(ROOT/'tests/fixtures/prog_skills_jerry10.txt')
        shifted=samples(ROOT/'static/prog_skills_pursuit.txt')
        self.assertEqual(len(original),len(shifted))
        for (x,y,speed),(sx,sy,sspeed) in zip(original,shifted):
            self.assertAlmostEqual(sx,-y,places=6)
            self.assertAlmostEqual(sy,x+48,places=6)
            self.assertEqual(speed,sspeed)
            # Renderer then applies its existing -48 Y offset exactly once.
            self.assertAlmostEqual(sy-48,x,places=6)

    def test_start_endpoint_and_ghost_preserved(self):
        info=importer.inspect_path((ROOT/'static/prog_skills_pursuit.txt').read_bytes())
        self.assertEqual(info['start'],(60.5,-5))
        self.assertEqual(info['endpoint'],(60.5,48))
        self.assertEqual(info['stop_index'],80)
        self.assertEqual(info['points'],83)
        self.assertEqual(samples(ROOT/'static/prog_skills_pursuit.txt')[-1],(80.086,52.048,0))

    def test_explicit_calls_at_marker_do_not_reseed_pose(self):
        source=(ROOT/'src/autons.cpp').read_text()
        skills=source.split('void progSkills() {',1)[1].split('// test / tuning routines',1)[0]
        before,after=skills.split('// APPEND PURE PURSUIT BENCHMARK HERE:',1)
        active=re.sub(r'/\*.*?\*/|//[^\n]*','',before,flags=re.S)
        self.assertEqual(re.findall(r'chassis\.moveToPoint\(([^;]+)\);',active)[-1],
                         '60.5, -5, 750, {.forwards = true}')
        self.assertIn('ASSET(prog_skills_pursuit_txt);',source)
        expected=['chassis.turnToHeading(315, 1250);',
                  'chassis.follow(prog_skills_pursuit_txt, 15, 4000, true);',
                  'chassis.turnToPoint(8, 48, 1000, {.forwards = false});',
                  'togglePistons.deploy();',
                  'chassis.driveStraight(5, 750);',
                  'cascade_bringup::startMoveToHeight(24);',
                  'chassis.moveToPoint(8, 46, 1500, {.forwards = false});']
        positions=[after.index(call) for call in expected]
        self.assertEqual(positions,sorted(positions))
        for reset in ['setPose(', 'startPose(', 'purePursuitBenchmark();']:
            self.assertNotIn(reset,after)
        self.assertLess(positions[-1],after.index('cascade_bringup::startLowerToBottom'))

if __name__=='__main__':unittest.main()
