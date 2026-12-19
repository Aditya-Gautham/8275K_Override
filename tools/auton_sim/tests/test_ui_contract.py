"""Static UI wiring checks complement the interactive browser acceptance passes."""
from html.parser import HTMLParser
from pathlib import Path
import re
import unittest

WEB = Path(__file__).resolve().parents[1] / 'web'


class Elements(HTMLParser):
    def __init__(self, html):
        super().__init__()
        self.nodes = []
        self.button_text = {}
        self.button_menu = {}
        self.summaries = {}
        self._button = None
        self._details = []
        self.feed(html)

    def handle_starttag(self, tag, attrs):
        attrs = dict(attrs)
        self.nodes.append((tag, attrs))
        if tag == 'details':
            self._details.append(attrs.get('id'))
        elif tag == 'summary':
            self.summaries[self._details[-1]] = attrs
        elif tag == 'button':
            self._button = attrs.get('id') or attrs.get('data-panel')
            if self._button:
                self.button_text[self._button] = ''
                self.button_menu[self._button] = self._details[-1] if self._details else None

    def handle_data(self, text):
        if self._button:
            self.button_text[self._button] += text

    def handle_endtag(self, tag):
        if tag == 'button':
            self._button = None
        elif tag == 'details':
            self._details.pop()


class UIContractTests(unittest.TestCase):
    def test_collision_mode_and_legacy_playback_contract(self):
        self.assertIn("settings.robotCollisions??'off'",(WEB/'auton-session.mjs').read_text())
        for filename in ['app.js','plan-playback.mjs']:
            script=(WEB/filename).read_text()
            self.assertIn('restoreForm(run??session)',script)
            self.assertIn('syncCollisionControl',script)
            self.assertIn('contacts',script)
        self.assertEqual(self.ids['robotCollisions'][0],'select')
        self.assertIn('<option value="off" selected>', (WEB/'index.html').read_text())
        self.assertIn('recorded blocking', (WEB/'index.html').read_text())

    def setUp(self):
        self.elements = Elements((WEB / 'index.html').read_text())
        self.nodes = self.elements.nodes
        self.ids = {a['id']: (tag, a) for tag, a in self.nodes if 'id' in a}

    def test_unique_ids_and_literal_script_targets_exist(self):
        ids = [a['id'] for _, a in self.nodes if 'id' in a]
        self.assertEqual(len(ids), len(set(ids)))
        for filename in ('app.js', 'plan-playback.mjs', 'real-playback.mjs',
                         'studio.mjs', 'telemetry.mjs', 'driver-workspace.mjs', 'auton-session.mjs'):
            with self.subTest(filename=filename):
                script = (WEB / filename).read_text()
                for target in re.findall(r"""(?:\$|getElementById)\(['"]([^'"]+)['"]\)""", script):
                    self.assertIn(target, self.ids)

    def test_direct_tool_buttons_and_field_return(self):
        for _, attrs in self.nodes:
            self.assertNotIn(attrs.get('role'), ('tablist', 'tab', 'tabpanel'))
        self.assertTrue(any(tag == 'nav' and a.get('aria-label') == 'Studio tools'
                            for tag, a in self.nodes))
        tools = {a['data-workspace']: a for tag, a in self.nodes
                 if tag == 'button' and 'data-workspace' in a and 'hidden' not in a}
        names = {'metrics': 'Graphs', 'real': 'Video', 'recording': 'Record', 'driver':'Driver',
                 'configuration': 'Robot configuration'}
        self.assertEqual(tools.keys(), names.keys())
        for workspace, button in tools.items():
            name = button.get('aria-label') or self.elements.button_text[button['id']].strip()
            self.assertEqual(name, names[workspace])
            self.assertNotEqual(button.get('tabindex'), '-1')
            self.assertEqual(button['aria-controls'], workspace)
            self.assertEqual(button['aria-pressed'], 'false')
            panel = self.ids[workspace][1]
            self.assertEqual(panel['aria-labelledby'], button['id'])
            self.assertIn('hidden', panel)
        self.assertNotIn('hidden', self.ids['playback'][1])
        self.assertIn('hidden', self.ids['backField'][1])
        self.assertEqual(self.elements.button_text['backField'].strip(), 'Auton')
        self.assertEqual(self.ids['backField'][1]['aria-controls'], 'playback')
        for filename in ('app.js', 'plan-playback.mjs'):
            script = (WEB / filename).read_text()
            self.assertIn('./studio.mjs', script)
            self.assertIn('./telemetry.mjs', script)
            self.assertNotIn('aria-selected', script)

    def test_first_simulation_uses_same_picker_and_runner_in_both_renderers(self):
        self.assertIn('hidden', self.ids['autonStart'][1])
        self.assertIn('autonPicker', self.ids)
        for filename in ('app.js', 'plan-playback.mjs'):
            script = (WEB / filename).read_text()
            self.assertIn('prepareControls(session)', script)
            self.assertIn('rebuildPlayback(session,', script)
            self.assertIn('showPlaybackControls(', script)
        self.assertIn('showPlaybackControls({recording:false})', (WEB/'plan-playback.mjs').read_text())

    def test_driver_is_independent_of_playback_and_robot_io(self):
        buttons = [attrs['data-key'] for tag,attrs in self.nodes if 'data-key' in attrs]
        self.assertCountEqual(buttons,['KeyW','KeyA','KeyS','KeyD','ArrowUp','ArrowDown','KeyB','KeyC','KeyO','KeyT'])
        for code in ['driverScene','driverReset','driverStop','driverViews']:
            self.assertIn(code,self.ids)
        for filename in ('app.js','plan-playback.mjs'):
            script = (WEB/filename).read_text()
            self.assertIn('driver.enter(run)',script)
            self.assertIn('driver.leave()',script)
            self.assertIn("if(workspace==='driver'||!run",script)
        for filename in ['driver-input.mjs','driver-workspace.mjs','driver-model.mjs']:
            script = (WEB/filename).read_text()
            for forbidden in ('/api/simulate','navigator.serial','navigator.usb','run.frames'):
                self.assertNotIn(forbidden,script)

    def test_inspector_drill_in_and_shortcuts(self):
        self.assertNotIn('hidden', self.ids['inspect'][1])
        panels = {a['data-panel'] for tag, a in self.nodes if tag == 'button' and 'data-panel' in a}
        self.assertEqual(panels, {'source', 'collisions', 'warnings', 'object'})
        for panel in panels:
            attrs = self.ids[panel][1]
            self.assertIn('hidden', attrs)
            self.assertEqual(self.elements.button_text[panel].strip(), attrs['aria-label'])
        for control, label in (('overviewBack', 'Back to overview'),
                               ('hideInspector', 'Hide inspector'), ('openInspector', 'Show inspector')):
            tag, attrs = self.ids[control]
            self.assertEqual(tag, 'button')
            self.assertEqual(attrs['aria-label'], label)
        self.assertIn('hidden', self.ids['overviewBack'][1])
        for control in ('openInspector', 'hideInspector'):
            self.assertEqual(self.ids[control][1]['aria-controls'], 'inspector')
        studio = (WEB / 'studio.mjs').read_text()
        self.assertRegex(studio, r"""\.key\s*===\s*['"]Escape['"]""")
        self.assertRegex(studio, r"""\.key(?:\.toLowerCase\(\))?\s*===\s*['"][iI]['"]""")

    def test_playback_controls_and_step_menu(self):
        self.assertEqual(self.ids['stepMenu'][0], 'details')
        self.assertEqual(self.elements.summaries['stepMenu']['aria-label'], 'Step and jump')
        for control in ('restart', 'previousFrame', 'nextFrame', 'nextRelease'):
            self.assertEqual(self.elements.button_menu[control], 'stepMenu')
            self.assertTrue(self.elements.button_text[control].strip())
        for control in ('previousCommand', 'play', 'nextCommand'):
            self.assertIsNone(self.elements.button_menu[control])
            self.assertTrue(self.ids[control][1]['aria-label'])
        for control in ['timeline', 'speed', 'selection',
                        'fit', 'focus', 'localView', 'trail', 'exportRun', 'exportInventory']:
            self.assertIn(control, self.ids)

    def test_graph_labels_and_configuration_validation(self):
        charts = [a for tag, a in self.nodes if tag == 'canvas']
        self.assertEqual(len(charts), 6)
        for chart in charts:
            self.assertIn('versus time', chart['aria-label'])
        for _, attrs in self.nodes:
            if attrs.get('type') == 'number':
                self.assertIn('required', attrs)
                self.assertIn('min', attrs)
                self.assertIn('max', attrs)

    def test_assisted_interactions_are_selectable_and_labeled(self):
        self.assertEqual(self.ids['interactionMode'][0],'select')
        self.assertEqual(self.ids['scoreRadius'][1]['value'],'6')
        script=(WEB / 'app.js').read_text()
        for label in ('Illustrative placements','not official points','Held objects','Placed on goal (illustrative)'):
            self.assertIn(label,script)

    def test_cups_are_translucent_and_starting_stack_is_editable(self):
        self.assertEqual(self.ids['firstGoalStartingPins'][1]['value'],'4')
        self.assertEqual(self.ids['firstGoalId'][0],'select')
        script=(WEB / 'app.js').read_text()
        self.assertIn("{transparent:true,opacity:.55,depthWrite:false}",(WEB / 'field-render.mjs').read_text())
        self.assertIn('Pins in display stack',script)
        self.assertIn('Cups in display stack',script)

    def test_dimensioned_field_controls(self):
        self.assertEqual(self.ids['fieldRotationDeg'][0],'select')
        self.assertEqual(self.ids['rotateField90'][1]['type'],'checkbox')
        html=(WEB/'index.html').read_text()
        self.assertLess(html.index('id="routine"'),html.index('id="rotateField90"'))
        self.assertLess(html.index('id="rotateField90"'),html.index('id="preset"'))
        self.assertEqual(self.ids['perimeter'][0],'select')
        self.assertIn('fieldBasis',self.ids)

    def test_docking_controls_are_explicit_and_labeled_assumed(self):
        self.assertEqual(self.ids['matchloaderDock'][1]['type'],'checkbox')
        for coordinate in ['dockX','dockY']:
            self.assertEqual(self.ids[coordinate][1]['type'],'number')
        self.assertIn('Assumed guide',(WEB/'index.html').read_text())
        self.assertIn('CONTACT · assumed guide',(WEB/'app.js').read_text())

    def test_recording_camera_controls_and_strict_download_gate(self):
        for control in ('recordStart', 'recordCurrent', 'recordStop', 'recordDownload',
                        'recordPreview', 'recordStatus', 'recordSize', 'cameraFov'):
            self.assertIn(control, self.ids)
        self.assertEqual(self.ids['recordPreview'][0], 'video')
        script = (WEB / 'app.js').read_text()
        self.assertIn('$(id).prepend(viewport)', script)
        self.assertIn('!downloadableSize(videoBlob.size)', script)
        self.assertIn('renderer.render(scene,camera)', script)
        self.assertIn('copyVideoFrame()', script)
        self.assertIn('visibilitychange', script)
        self.assertNotIn('getDisplayMedia', script)
        self.assertNotIn('getUserMedia', script)

    def test_real_playback_has_independent_video_and_label_controls(self):
        for name in ('realVideo','realChoose','realStart','realEnd','realTimeline','realRows',
                     'realExport','realImport','realCsv','realRunNotice','realUndo'):
            self.assertIn(name,self.ids)
        script=(WEB/'real-playback.mjs').read_text()
        self.assertIn('URL.createObjectURL(file)',script)
        self.assertIn('localStorage.setItem',script)
        self.assertNotIn('fetch(',script)
        self.assertIn("if(workspace==='real'){realPlayback.keyboard(e);return;}",(WEB/'app.js').read_text())
        app=(WEB/'app.js').read_text()
        self.assertLess(app.index("const initialState="),app.index('new THREE.WebGLRenderer'))

    def test_webgl_failure_loads_2d_playback_instead_of_a_blank_workspace(self):
        app=(WEB/'app.js').read_text()
        self.assertIn("if(!renderer){",app)
        self.assertIn("await startPlanPlayback({initialState,realPlayback,driver})",app)
        script=(WEB/'plan-playback.mjs').read_text()
        self.assertIn("canvas.getContext('2d')",script)
        self.assertNotIn('new THREE.WebGLRenderer',script)
        self.assertIn('2D compatibility view',script)
        self.assertIn('no clearance verdict',script)
        self.assertIn("realPlayback.setRun(run)",script)


if __name__ == '__main__':
    unittest.main()
