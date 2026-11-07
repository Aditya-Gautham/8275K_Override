import test from 'node:test';
import assert from 'node:assert/strict';
import {defaultFieldRotation,routineFieldPreset,rotationToggleState} from '../web/field-settings.mjs';

test('Skills defaults rotated; match and sandbox default to the drawing orientation',()=>{
  assert.equal(defaultFieldRotation('skills'),90);
  assert.equal(defaultFieldRotation('match'),0);
  assert.equal(defaultFieldRotation('sandbox'),0);
});
test('switching a known routine selects its field; custom/diagnostic routes retain operator choice',()=>{
  for(const routine of ['progSkills','skills'])assert.equal(routineFieldPreset(routine),'skills');
  for(const routine of ['elims','soloAWP','leftQual','rightQual'])assert.equal(routineFieldPreset(routine),'match');
  for(const routine of ['autonNone','turn90','myRoute'])assert.equal(routineFieldPreset(routine),null);
});
test('toolbar toggle reflects 0/90 and distinguishes advanced 180/270 overrides',()=>{
  assert.deepEqual(rotationToggleState(0),{checked:false,indeterminate:false});
  assert.deepEqual(rotationToggleState(90),{checked:true,indeterminate:false});
  for(const angle of [180,270])assert.deepEqual(rotationToggleState(angle),{checked:false,indeterminate:true});
});
