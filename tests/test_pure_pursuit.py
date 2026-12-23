import importlib.util
import math
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('jerry_import', ROOT/'tools/import_jerry_path.py')
importer = importlib.util.module_from_spec(spec)
spec.loader.exec_module(importer)


class PurePursuitTests(unittest.TestCase):
    def test_export_endpoint_is_not_ghost(self):
        data = (ROOT/'static/pure_pursuit_benchmark.txt').read_bytes()
        info = importer.inspect_path(data)
        self.assertEqual(info['start'], (-53, -60.5))
        self.assertEqual(info['endpoint'], (-2, -62.5))
        self.assertEqual(info['points'], 81)
        self.assertEqual(info['stop_index'], 78)
        last = data.split(b'endData', 1)[0].splitlines()[-1]
        self.assertEqual(tuple(map(float, last.split(b','))), (4.769, -81.32, 0))

    def test_actual_controller_safety_and_geometry(self):
        with tempfile.TemporaryDirectory() as folder:
            binary = Path(folder)/'pursuit'
            subprocess.run(['clang++','-std=c++20','-Wall','-Wextra','-Werror',
                            '-fsanitize=address,undefined','-g','-Itests/motion_fakes','-Iinclude',
                            'tests/pure_pursuit_tests.cpp','src/lemlib/chassis/motions/pursuit.cpp',
                            'src/lemlib/util.cpp','src/lemlib/pose.cpp','src/lemlib/timer.cpp',
                            '-o',str(binary)],cwd=ROOT,check=True)
            subprocess.run([str(binary)],check=True)

    def test_parser_rejects_invalid_exports(self):
        for data in (b'0,0,60\n0,24,0', b'0,0,nan\n0,24,0\nendData',
                     b'0,0,128\n0,24,0\nendData', b'0,0,60\n0,24,0\n0,44,20\nendData'):
            with self.assertRaises(ValueError):
                importer.inspect_path(data)

    def test_owned_output_and_explicit_calls(self):
        source = (ROOT/'src/lemlib/chassis/motions/pursuit.cpp').read_text()
        for forbidden in ('->move(', 'pros::Task', 'requestMotionStart();'):
            self.assertNotIn(forbidden, source)
        self.assertIn('motiontest::writeOutput', source)
        self.assertIn('requestMotionStartBounded()', source)
        route = (ROOT/'src/autons.cpp').read_text().split('void purePursuitBenchmark()',1)[1].split('\n}',1)[0]
        self.assertIn('startPose(-53, -60.5, 90)',route)
        turn = route.index('chassis.turnToHeading(45, 1250);')
        follow = route.index('chassis.follow(pure_pursuit_benchmark_txt, 15, 4000, true);')
        self.assertLess(turn, follow)
        self.assertNotRegex(route, r'(?:cascade\.|superstructure\.cascade\(\))')
        self.assertNotIn('manualClaw.',route)


if __name__ == '__main__':
    unittest.main()
