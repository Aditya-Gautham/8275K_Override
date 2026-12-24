"""Validate the retained Skills-frame path without executing the retired route."""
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
        # The retained Skills asset is the checked-in benchmark export in the
        # Skills frame, not the older Jerry 10 fixture.
        original=samples(ROOT/'static/pure_pursuit_benchmark.txt')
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
        self.assertEqual(info['endpoint'],(62.5,46))
        self.assertEqual(info['stop_index'],78)
        self.assertEqual(info['points'],81)
        self.assertEqual(samples(ROOT/'static/prog_skills_pursuit.txt')[-1],(81.32,52.769,0))

    def test_explicit_calls_at_marker_do_not_reseed_pose(self):
        source=(ROOT/'src/autons.cpp').read_text()
        skills=source.split('void progSkills() {',1)[1].split('// test / tuning routines',1)[0]
        before,after=skills.split('// APPEND PURE PURSUIT BENCHMARK HERE:',1)
        active=re.sub(r'/\*.*?\*/|//[^\n]*','',before,flags=re.S)
        self.assertEqual(re.findall(r'chassis\.moveToPoint\(([^;]+)\);',active)[-1],
                         '60.5, -5, 1500, {.forwards = true, .minSpeed = 25, .earlyExitRange = 1}')
        self.assertIn('ASSET(prog_skills_pursuit_txt);',source)
        expected=['chassis.turnToPoint(39.625, 3.5, 750,',
                  'chassis.follow(prog_skills_pursuit_txt, 13, 2500, true);',
                  'chassis.driveStraight(5, 500);',
                  'cascade_bringup::moveToHeight(12);',
                  'chassis.moveToPoint(8, 46, 1500,']
        positions=[after.index(call) for call in expected]
        self.assertEqual(positions,sorted(positions))
        for reset in ['setPose(', 'startPose(', 'purePursuitBenchmark();']:
            self.assertNotIn(reset,after)
        self.assertIn('cascade_bringup::stop();',after[positions[-1]:])

if __name__=='__main__':unittest.main()
