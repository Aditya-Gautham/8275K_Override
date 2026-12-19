import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from runner import execute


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


if __name__ == '__main__':
    unittest.main()
