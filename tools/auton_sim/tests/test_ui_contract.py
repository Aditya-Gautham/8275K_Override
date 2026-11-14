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
        self.feed(html)

    def handle_starttag(self, tag, attrs):
        self.nodes.append((tag, dict(attrs)))


class UIContractTests(unittest.TestCase):
    def test_collision_mode_and_legacy_playback_contract(self):
        for filename in ['app.js','plan-playback.mjs']:
            script=(WEB/filename).read_text()
            self.assertIn("run.settings.robotCollisions??'off'",script)
            self.assertIn('syncCollisionControl',script)
            self.assertIn('contacts',script)
        self.assertEqual(self.ids['robotCollisions'][0],'select')
        self.assertIn('<option value="off" selected>', (WEB/'index.html').read_text())
        self.assertIn('recorded blocking', (WEB/'index.html').read_text())

    def setUp(self):
        self.nodes = Elements((WEB / 'index.html').read_text()).nodes
        self.ids = {a['id']: (tag, a) for tag, a in self.nodes if 'id' in a}

    def test_unique_ids_and_literal_script_targets_exist(self):
        ids = [a['id'] for _, a in self.nodes if 'id' in a]
        self.assertEqual(len(ids), len(set(ids)))
        script = (WEB / 'app.js').read_text()
        for target in re.findall(r"\$\('([^']+)'\)", script):
            self.assertIn(target, self.ids)

    def test_tabs_are_labelled_and_playback_controls_retained(self):
        tabs = [a for _, a in self.nodes if a.get('role') == 'tab']
        self.assertEqual(len(tabs), 8)
        for tab in tabs:
            panel = self.ids[tab['aria-controls']][1]
            self.assertEqual(panel['aria-labelledby'], tab['id'])
            self.assertEqual(panel['role'], 'tabpanel')
        for control in ['play', 'previousFrame', 'nextFrame', 'timeline', 'speed',
                        'nextRelease', 'previousCommand', 'nextCommand', 'selection',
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

    def test_recording_tab_camera_controls_and_strict_download_gate(self):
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
        for target in re.findall(r"\$\('([^']+)'\)",script):self.assertIn(target,self.ids)
        self.assertIn('URL.createObjectURL(file)',script)
        self.assertIn('localStorage.setItem',script)
        self.assertNotIn('fetch(',script)
        self.assertIn("if(workspace==='real'){realPlayback.keyboard(e);return;}",(WEB/'app.js').read_text())
        app=(WEB/'app.js').read_text()
        self.assertLess(app.index("const initialState="),app.index('new THREE.WebGLRenderer'))

    def test_webgl_failure_loads_2d_playback_instead_of_a_blank_workspace(self):
        app=(WEB/'app.js').read_text()
        self.assertIn("if(!renderer){",app)
        self.assertIn("await startPlanPlayback({initialState,realPlayback})",app)
        script=(WEB/'plan-playback.mjs').read_text()
        self.assertIn("canvas.getContext('2d')",script)
        self.assertNotIn('new THREE.WebGLRenderer',script)
        self.assertIn('2D compatibility view',script)
        self.assertIn('no clearance verdict',script)
        self.assertIn("realPlayback.setRun(run)",script)
        for target in re.findall(r"\$\('([^']+)'\)",script):self.assertIn(target,self.ids)


if __name__ == '__main__':
    unittest.main()
