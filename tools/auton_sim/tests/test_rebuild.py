import hashlib
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from runner import ROOT, execute


class RebuildTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.source = Path(folder.name) / 'autons.cpp'
        self.options = {'preset': 'skills', 'robotCollisions': 'fixed', 'fitStart': True}

    def write_route(self, target):
        self.source.write_text(
            'void testRoute() {\n'
            '    chassis.setPose(33.5, 0, 90);\n'
            '    superstructure.claw().intake();\n'
            f'    chassis.moveToPoint({target}, 0, 250);\n'
            '    superstructure.claw().outtake();\n'
            '    superstructure.claw().stop();\n'
            '}\n', encoding='utf-8')

    def test_saved_edit_invalidates_replay_and_uses_new_waypoint(self):
        self.write_route(37)
        original = execute(self.source, 'testRoute', self.options, preview=True)
        self.assertEqual(original['frames'][0]['x'], 33.5)
        self.assertEqual(original['motions'][0]['target'][:2], [37, 0])
        self.assertEqual([(e['line'], e['state']) for e in original['events'] if e['type'] == 'claw'],
                         [(3, 'CLOSED'), (5, 'OPEN')])
        self.assertTrue(any(e['line'] == 6 and e['type'] == 'claw-stop' for e in original['events']))
        self.assertEqual(original['settings']['robotCollisions'], 'off')
        self.assertEqual(original['requestedSettings']['robotCollisions'], 'fixed')
        self.assertEqual(original['objectStates'][0], original['objectStates'][-1])
        cached = execute(self.source, 'testRoute', self.options, preview=True, cached_run=original)
        self.assertIs(cached, original)

        self.write_route(38)
        updated = execute(self.source, 'testRoute', self.options, preview=True, cached_run=original)
        self.assertNotEqual(updated['sourceSha256'], original['sourceSha256'])
        self.assertEqual(updated['motions'][0]['target'][:2], [38, 0])

    def test_save_during_build_does_not_publish_old_playback(self):
        self.write_route(37)
        def save_before_render(phase):
            if phase == 'Preparing quick playback':
                self.write_route(38)
        with self.assertRaisesRegex(RuntimeError, 'saved again during the build'):
            execute(self.source, 'testRoute', self.options, preview=True, progress=save_before_render)

    def test_current_skills_rebuilds_with_p10_motion_and_intake_metadata(self):
        source = ROOT / 'src/autons.cpp'
        if 'reverseIntoMatchloader(' not in source.read_text():
            self.skipTest('Saved route has no P10 docking step')
        run = execute(source, 'progSkills', self.options, preview=True)
        self.assertTrue(run['complete'])
        docks = [m for m in run['motions'] if m['kind'] == 'DOCK']
        self.assertEqual(len(docks), 6)
        for motion in docks:
            self.assertEqual(motion['exit'], 'EARLY_EXIT')
            self.assertIsNotNone(motion['dockRawMedianMm'])
            self.assertLessEqual(abs(motion['dockGapMm'] - motion['dockTargetMm']), motion['dockToleranceMm'])
        self.assertEqual(sum(e.get('intent') == 'INTAKE' for e in run['events']), len(docks))
        self.assertEqual(sum(e['type'] == 'warning' and 'P10 uses an ideal plane' in e['text']
                             for e in run['events']), 1)

    def test_studio_rebuilds_current_skills_route(self):
        source = ROOT / 'src/autons.cpp'
        run = execute(source, 'progSkills', self.options, preview=True)
        self.assertTrue(run['complete'])
        self.assertTrue(run['preview'])
        self.assertEqual(run['sourceSha256'], hashlib.sha256(source.read_bytes()).hexdigest())
        self.assertTrue(any(m['kind'] == 'POINT' for m in run['motions']))
        self.assertTrue(any(e['type'] == 'claw' and e.get('intent') == 'INTAKE' for e in run['events']))

    def test_skills_replays_all_cycles_after_p10_faults(self):
        source = (ROOT / 'src/autons.cpp').read_text()
        # Exercise the unchanged route with an invalid wall incidence at each
        # dock, without editing firmware or introducing a runtime fault option.
        fault = 'constexpr float squareHeadingDeg = 0;'
        if fault not in source:
            self.skipTest('Saved route has no P10 docking step')
        self.source.write_text(source.replace(fault, 'constexpr float squareHeadingDeg = 180;', 1))
        run = execute(self.source, 'progSkills', self.options, trace_only=True, preview=True)
        motions = run['motions']
        docks = [i for i, m in enumerate(motions) if m['kind'] == 'DOCK']
        self.assertTrue(run['complete'])
        self.assertEqual(len(docks), 6)
        self.assertTrue(all(motions[i]['exit'] == 'SENSOR_FAULT' for i in docks))
        for i in docks:
            self.assertEqual(motions[i+1]['kind'], 'POINT')
            self.assertIn(motions[i+1]['target'][:2], ([58, 0], [58.5, 0]))
            self.assertTrue(motions[i+1]['forwards'])


if __name__ == '__main__':
    unittest.main()
