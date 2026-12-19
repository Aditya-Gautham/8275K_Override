"""Run the actual follower through the existing simulator, not a drawn approximation."""
import hashlib
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import runner


class PursuitTests(unittest.TestCase):
    def test_benchmark_full_pipeline(self):
        source = runner.ROOT/'src/autons.cpp'
        before = source.read_bytes()
        r = runner.execute(source, 'purePursuitBenchmark', {'robotCollisions':'off'})
        self.assertTrue(r['complete'])
        # The manually editable follow-up motions are separate from this path.
        self.assertEqual([m['kind'] for m in r['motions'][:2]], ['TURN','PATH'])
        turn,path = r['motions'][:2]
        self.assertEqual(turn['exit'],'SMALL_SETTLE')
        self.assertEqual(turn['target'][2], 45)
        self.assertEqual(path['exit'],'EARLY_EXIT')
        self.assertTrue(path['forwards'])
        self.assertEqual(path['lookaheadIn'],15)
        self.assertEqual(path['timeoutMs'],4000)
        points = (runner.ROOT/'static/pure_pursuit_benchmark.txt').read_text().split('endData')[0].strip().splitlines()
        # Stop at the first zero-speed sample. Jerry appends a duplicate
        # stop and a lookahead-only ghost point beyond the physical endpoint.
        samples = [[float(v) for v in line.split(',')] for line in points]
        target = next(row[:2] for row in samples if row[2] == 0)
        self.assertEqual(target, [-2, -62.5])
        self.assertEqual(path['target'][:2],target)
        self.assertEqual(path['pathPointCount'],len(points))
        self.assertEqual(r['settings']['routeOffsetY'],0)
        self.assertFalse(r['settings']['matchloaderDock'])
        start,end = r['frames'][0],r['frames'][-1]
        self.assertEqual([start[k] for k in ('x','y','heading')],[-53,-60.5,90])
        path_end = next(f for f in r['frames'] if f['t'] == path['end'])
        self.assertLess(math.hypot(path_end['x']-target[0],path_end['y']-target[1]),1)
        self.assertEqual((end['left'],end['right']),(0,0))
        active = [f for f in r['frames'] if path['start'] < f['t'] < path['end']]
        self.assertTrue(all(f['left']+f['right'] >= -.001 for f in active))
        self.assertIn('chassis.follow',r['source'].splitlines()[path['line']-1])
        self.assertEqual(source.read_bytes(),before)
        for asset in r['pathAssets']:
            self.assertEqual(asset['sha256'],hashlib.sha256((runner.ROOT/asset['file']).read_bytes()).hexdigest())

    def test_asset_embedding_and_cache(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder)
            (root/'static').mkdir()
            source=root/'route.cpp'
            source.write_text('ASSET(curve_txt); ASSET(unused_txt);\nvoid route() { chassis.follow(curve_txt,6,2000,true); }')
            asset=root/'static/curve.txt'
            asset.write_text('0,0,60\n0,24,0\nendData\n')
            with patch.object(runner,'ROOT',root):
                before=runner.generate(source,'route')
                self.assertNotIn('unused_txt',before)
                asset.write_text('0,0,70\n0,24,0\nendData\n')
                self.assertNotEqual(before,runner.generate(source,'route'))
                asset.unlink()
                with self.assertRaisesRegex(ValueError,'Path asset curve_txt'):
                    runner.generate(source,'route')


if __name__ == '__main__':
    unittest.main()
