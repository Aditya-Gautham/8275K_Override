import test from 'node:test';
import assert from 'node:assert/strict';
import {nearestPickup,nearestGoal} from '../interactions.mjs';
import {simulate} from '../physics.mjs';

const objects=[
  {id:'PIN-A',kind:'pin',comboGroup:'A',x:2,y:0},
  {id:'CUP-A',kind:'cup',comboGroup:'A',x:3,y:0},
  {id:'PIN-B',kind:'pin',comboGroup:'B',x:20,y:0},
  {id:'CUP-B',kind:'cup',comboGroup:'B',x:21,y:0},
];
test('nearest paired combo, stable identities, exclusion and no invented cup',()=>{
  assert.deepEqual(nearestPickup(objects,o=>o,{x:0,y:0}).objects.map(o=>o.id),['PIN-A','CUP-A']);
  assert.deepEqual(nearestPickup(objects,o=>o,{x:0,y:0},new Set(['PIN-A','CUP-A'])).objects.map(o=>o.id),['PIN-B','CUP-B']);
  assert.deepEqual(nearestPickup(objects.slice(0,1),o=>o,{x:0,y:0}).objects.map(o=>o.id),['PIN-A']);
  assert.equal(nearestPickup([],o=>o,{x:0,y:0}),null);
  const wrongGroup=[objects[0],{...objects[1],comboGroup:'OTHER'}];
  assert.equal(nearestPickup(wrongGroup,o=>o,{x:0,y:0}).objects.length,1);
});
test('goal zone has a boundary and handles an empty scenario',()=>{
  const goals=[{id:'A',x:0,y:0},{id:'B',x:30,y:0}];
  assert.equal(nearestGoal(goals,{x:6,y:0},6).goal.id,'A');
  assert.equal(nearestGoal(goals,{x:6.001,y:0},6),null);
  assert.equal(nearestGoal([],{x:0,y:0}),null);
});
function route(commands,move=true) {
  return {settings:{preset:'skills',routeOffsetY:0,gripOffsetZ:0,gripOffsetMeasured:true,
    captureRadius:2,captureHalfHeight:2,preload:'none',interactionMode:'nearest-combo',scoreRadius:6},
    config:{bottomHeightIn:3.8,initialClawClosed:true},motions:[],events:commands.map(([t,state],i)=>({t,state,line:i+1,type:'claw'})),
    frames:Array.from({length:21},(_,i)=>{
      const t=i*5,claw=commands.filter(c=>c[0]<=t).at(-1);
      return {t,x:-23.545,y:move&&t>=20?-38.095:-59.625,heading:0,height:10,targetHeight:10,line:1,clawClosed:claw?.[1]==='CLOSED'};
    })};
}
test('close carries both pieces with robot, open places on goal, later close cannot steal scored pieces',async()=>{
  const run=await simulate(route([[0,'OPEN'],[10,'CLOSED'],[15,'CLOSED'],[30,'OPEN'],[40,'CLOSED']]));
  const grasps=run.events.filter(e=>e.type==='grasp');
  assert.equal(grasps.length,2,'held close is idempotent');
  assert.equal(grasps[0].objectIds.length,2);
  const held=run.frames.find(f=>f.t===20);
  assert.deepEqual(held.heldIds,grasps[0].objectIds);
  for(const id of held.heldIds) {
    const position=run.objectStates[4][run.objectIds.indexOf(id)];
    assert.ok(Math.abs(position[0]-held.grip[0])<.001 && Math.abs(position[1]-held.grip[1])<.001);
  }
  assert.equal(run.placements.length,1);
  assert.equal(run.placements[0].goalId,'R-S');
  assert.ok(grasps[1].objectIds.every(id=>!run.placements[0].objectIds.includes(id)));
  const released=run.frames.find(f=>f.t===30);
  assert.equal(released.placedCount,1);assert.deepEqual(released.heldIds,[]);
  assert.equal(run.physics.scoreValidation,false);
  assert.ok(run.events.some(e=>e.type==='illustrative-score'));
});
test('release away from goal drops a combo without a score',async()=>{
  const run=await simulate(route([[0,'OPEN'],[10,'CLOSED'],[30,'OPEN']],false));
  assert.equal(run.placements.length,0);
  assert.equal(run.frames.at(-1).held,null);
  assert.ok(run.warnings.some(w=>w.code==='OFF_GOAL'));
  assert.equal(run.frames.at(-1).scoredIds.length,0);
});
test('successive releases build a visible stack from distinct assemblies',async()=>{
  const run=await simulate(route([[0,'OPEN'],[10,'CLOSED'],[30,'OPEN'],[40,'CLOSED'],[60,'OPEN']]));
  assert.equal(run.placements.length,2);
  const [a,b]=run.placements;
  assert.equal(a.goalId,b.goalId);assert.equal(b.level,2);
  assert.ok(b.objectIds.every(id=>!a.objectIds.includes(id)));
  const last=run.objectStates.at(-1);
  const firstZ=last[run.objectIds.indexOf(a.objectIds[0])][2];
  const secondZ=last[run.objectIds.indexOf(b.objectIds[0])][2];
  assert.ok(Math.abs(secondZ-firstZ-6.5)<.001);
  assert.equal(run.frames.at(-1).placedCount,2);
});
test('contact-physics option retains reach/height gates instead of assisted pickup',async()=>{
  const input=route([[0,'OPEN'],[10,'CLOSED']]);input.settings.interactionMode='physics';
  const run=await simulate(input);
  assert.equal(run.physics.interactionMode,'physics');assert.equal(run.placements.length,0);
  assert.equal(run.frames.at(-1).held,null);
  assert.ok(run.warnings.some(w=>w.code==='EMPTY_GRAB'));
});
test('same-timestamp commands are processed in order and assisted replay is deterministic',async()=>{
  const input=route([[0,'OPEN'],[25,'CLOSED'],[25,'OPEN']]);
  const a=await simulate(structuredClone(input)),b=await simulate(structuredClone(input));
  assert.equal(a.placements.length,1);assert.equal(a.frames.at(-1).held,null);
  assert.deepEqual(a.objectStates,b.objectStates);assert.deepEqual(a.placements,b.placements);
});
