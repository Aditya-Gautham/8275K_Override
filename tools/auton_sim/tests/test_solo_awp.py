"""Verify the real Solo AWP source runs through host-only mechanism adapters."""
from pathlib import Path
import sys
import tempfile
import unittest

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
from runner import ROOT, execute, validate


class SoloAwpTests(unittest.TestCase):
    def run_solo(self, optical):
        return execute(ROOT / 'src/autons.cpp', 'soloAWP',
                       {'preset': 'match', 'opticalToggle': optical}, trace_only=True)

    def test_actual_solo_route_waits_for_gate_then_runs_its_lift_and_drive(self):
        run = self.run_solo('match')
        self.assertTrue(run['complete'], run['events'])
        self.assertGreater(len(run['motions']), 10)
        gate = [e for e in run['events'] if e['type'] == 'optical-toggle']
        self.assertEqual([e['state'] for e in gate], ['WAITING', 'MATCHED', 'WAITING', 'MATCHED'])
        self.assertIn('synthetic', gate[-1]['text'])
        self.assertGreaterEqual(run['motions'][0]['start'], gate[1]['t'])
        self.assertGreaterEqual(gate[2]['t'], run['motions'][-1]['end'])
        self.assertTrue(any(e['type'] == 'lift-start' and 'Lower to height' in e['text']
                            for e in run['events']))
        lines = run['source'].splitlines()
        self.assertIn('alignToAlliance', lines[gate[-1]['line'] - 1])
        overrides = [e for e in run['events'] if e.get('intent') == 'INTAKE_OVERRIDE']
        self.assertEqual(len(overrides), 4)
        self.assertTrue(all('intakeOverride()' in lines[e['line'] - 1] for e in overrides))

    def test_solo_required_gate_prevents_drive_on_timeout_or_sensor_fault(self):
        for scenario, expected in [('timeout', 'TIMEOUT'), ('sensor-fault', 'SENSOR_FAULT')]:
            with self.subTest(scenario=scenario):
                run = self.run_solo(scenario)
                self.assertTrue(run['complete'])
                self.assertEqual(run['motions'], [])
                result = [e for e in run['events'] if e['type'] == 'optical-toggle'][-1]
                self.assertEqual(result['state'], expected)
                self.assertTrue(any(e['type'] == 'warning' and e['state'] == expected for e in run['events']))
        self.assertRaises(ValueError, validate, {'opticalToggle': 'unmodeled'})

    def test_route_uses_its_own_timeout_and_optional_gate_constant(self):
        with tempfile.TemporaryDirectory() as folder:
            source = Path(folder) / 'fixture.cpp'
            source.write_text('''
                constexpr bool SOLO_AWP_REQUIRE_TOGGLE = false;
                constexpr uint32_t SOLO_AWP_TOGGLE_TIMEOUT_MS = 130u;
                void testGate() {
                    const auto result = superstructure.activeToggle().alignToAlliance(SOLO_AWP_TOGGLE_TIMEOUT_MS);
                    if (SOLO_AWP_REQUIRE_TOGGLE && result != robot::subsystems::ActiveToggle::Result::Matched) return;
                    chassis.moveToPoint(0, 3, 500);
                }
            ''', encoding='utf-8')
            run = execute(source, 'testGate', {'opticalToggle': 'timeout'}, trace_only=True)
        result = next(e for e in run['events'] if e['type'] == 'optical-toggle' and e['state'] == 'TIMEOUT')
        self.assertEqual(result['t'], 130)
        self.assertEqual(run['motions'][0]['start'], 130)

    def test_partial_descent_is_downward_only_and_does_not_operate_claw(self):
        with tempfile.TemporaryDirectory() as folder:
            source = Path(folder) / 'fixture.cpp'
            source.write_text('''
                void testLower() {
                    cascade_bringup::moveToHeight(20, 3000, {.minVoltage=12,.maxVoltage=12});
                    if (!cascade_bringup::waitForHeight()) throw std::runtime_error("raise failed");
                    cascade_bringup::lowerToHeight(12, 3000, {.maxVoltage=4});
                    if (!cascade_bringup::waitForHeight()) throw std::runtime_error("lower failed");
                    cascade_bringup::lowerToHeight(30);
                    if (!cascade_bringup::waitForHeight()) throw std::runtime_error("raise target should hold");
                }
            ''', encoding='utf-8')
            run = execute(source, 'testLower', trace_only=True)
        self.assertTrue(run['complete'], run['events'])
        start, higher = [e['t'] for e in run['events'] if e['type'] == 'lift-start' and 'Lower to height' in e['text']]
        descent = [f for f in run['frames'] if start <= f['t'] < higher]
        self.assertTrue(any(f['liftMv'] < 0 for f in descent))
        self.assertTrue(all(-4000 <= f['liftMv'] <= 0 for f in descent))
        self.assertTrue(all(f['liftMv'] == 0 for f in run['frames'] if f['t'] >= higher))
        self.assertAlmostEqual(run['frames'][-1]['height'], 12, delta=.35)
        self.assertFalse(any(e['type'] == 'claw' for e in run['events']))


if __name__ == '__main__':
    unittest.main()
