import test from 'node:test';
import assert from 'node:assert/strict';
import {defaultFieldRotation,routineFieldPreset,rotationToggleState,routineFrameSettings,routineLabel} from '../web/field-settings.mjs';

test('Skills defaults rotated; match and sandbox default to the drawing orientation',()=>{
  assert.equal(defaultFieldRotation('skills'),90);
  assert.equal(defaultFieldRotation('match'),0);
  assert.equal(defaultFieldRotation('sandbox'),0);
});
test('switching a known routine selects its field; custom/diagnostic routes retain operator choice',()=>{
  for(const routine of ['progSkills','skills'])assert.equal(routineFieldPreset(routine),'skills');
  for(const routine of ['elims','soloAWP','fourPinStack','leftQual','rightQual'])assert.equal(routineFieldPreset(routine),'match');
  for(const routine of ['autonNone','turn90','myRoute'])assert.equal(routineFieldPreset(routine),null);
});
test('toolbar toggle reflects 0/90 and distinguishes advanced 180/270 overrides',()=>{
  assert.deepEqual(rotationToggleState(0),{checked:false,indeterminate:false});
  assert.deepEqual(rotationToggleState(90),{checked:true,indeterminate:false});
  for(const angle of [180,270])assert.deepEqual(rotationToggleState(angle),{checked:false,indeterminate:true});
});
test('pure pursuit uses field coordinates and switching back restores the route frame',()=>{
  assert.equal(routineFieldPreset('purePursuitBenchmark'),'match');
  assert.equal(routineLabel('purePursuitBenchmark'),'Pure Pursuit Benchmark');
  assert.deepEqual(routineFrameSettings('purePursuitBenchmark'),{routeOffsetY:0,matchloaderDock:false});
  assert.deepEqual(routineFrameSettings('progSkills'),{routeOffsetY:-48});
  assert.deepEqual(routineFrameSettings('fourPinStack'),{routeOffsetY:-48});
  assert.deepEqual(routineFrameSettings('custom'),{});
});
