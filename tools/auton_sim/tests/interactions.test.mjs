import test from 'node:test';
import assert from 'node:assert/strict';
import {nearestPickup,nearestGoal} from '../interactions.mjs';
import {simulate} from '../physics.mjs';
import {makeField,dimensions} from '../field.mjs';

test('only the middle wall cup carries a pin; each interior upright is a separate pair',()=>{
  const {objects}=makeField('skills');
  for(let i=1;i<=8;i++){
    for(const [cupId,pinId] of [[`CUP-${i}`,`PIN-${i}`],[`WALL-CUP-${i}-0`,`WALL-PIN-${i}`]]){
      const cup=objects.find(o=>o.id===cupId),pin=objects.find(o=>o.id===pinId);
      assert.deepEqual([pin.x,pin.y,pin.comboGroup],[cup.x,cup.y,cup.comboGroup]);
      assert.ok(Math.abs(pin.z-cup.z-dimensions.comboPitch)<.001);
      assert.deepEqual(nearestPickup(objects,o=>o,cup).objects,[cup,pin]);
    }
    for(const side of [-1,1]){
      const cup=objects.find(o=>o.id===`WALL-CUP-${i}-${side}`);
      assert.equal(cup.comboGroup,undefined);
      assert.equal(nearestPickup(objects,o=>o,cup),null);
      assert.equal(objects.some(o=>o.kind==='pin'&&o.x===cup.x&&o.y===cup.y),false);
    }
  }
});
test('no remote, separated, missing, horizontal or already-scored partners',()=>{
  const {objects}=makeField('skills'),cup=objects.find(o=>o.id==='CUP-1');
  const find=(grip,position=o=>o,unavailable)=>nearestPickup(objects,position,grip,unavailable);
  for(const id of ['CUP-1','PIN-1'])assert.equal(find(cup,o=>o,new Set([id])),null);
  assert.equal(find(cup,o=>o.id==='PIN-1'?{...o,x:o.x+5}:o),null);
  assert.equal(find({...cup,z:6}),null);
  assert.equal(find({...cup,x:cup.x+4}),null);
  assert.equal(find(objects.find(o=>o.id==='CROSS-PIN-1-0')),null);
  const single=makeField('sandbox').objects[0];
  assert.deepEqual(nearestPickup([single],o=>o,single).objects,[single]);
});
test('goal zone has a boundary and handles an empty scenario',()=>{
  const goals=[{id:'A',x:0,y:0},{id:'B',x:30,y:0}];
  assert.equal(nearestGoal(goals,{x:6,y:0},6).goal.id,'A');
  assert.equal(nearestGoal(goals,{x:6.001,y:0},6),null);
  assert.equal(nearestGoal([],{x:0,y:0}),null);
});
function route(commands,move=true,secondPickup=false) {
  return {settings:{preset:'skills',routeOffsetY:0,
    captureRadius:2,captureHalfHeight:2,preload:'none',interactionMode:'nearest-combo',scoreRadius:6},
    config:{bottomHeightIn:6,initialClawClosed:true},motions:[],events:commands.map(([t,state],i)=>({t:t*20,state,line:i+1,type:'claw'})),
    frames:Array.from({length:21},(_,i)=>{
      const t=i*5,claw=commands.filter(c=>c[0]<=t).at(-1);
      const y=secondPickup&&t>=40&&t<60?-14.545:move&&t>=20?-38.095:-59.625;
      return {t:t*20,x:-23.545,y,heading:0,height:6,targetHeight:6,line:1,clawClosed:claw?.[1]==='CLOSED'};
    })};
}
test('close carries both pieces with robot, open places on goal, later close cannot steal scored pieces',async()=>{
  const run=await simulate(route([[0,'OPEN'],[10,'CLOSED'],[15,'CLOSED'],[30,'OPEN'],[40,'CLOSED']]));
  const grasps=run.events.filter(e=>e.type==='grasp');
  assert.equal(grasps.length,1,'held close is idempotent and no distant fallback');
  assert.deepEqual(grasps[0].objectIds,['WALL-CUP-1-0','WALL-PIN-1']);
  const held=run.frames[4];
  assert.deepEqual(held.heldIds,grasps[0].objectIds);
  for(const id of held.heldIds) {
    const position=run.objectStates[4][run.objectIds.indexOf(id)];
    assert.ok(Math.abs(position[0]-held.grip[0])<.001 && Math.abs(position[1]-held.grip[1])<.001);
  }
  assert.equal(run.placements.length,1);
  assert.equal(run.placements[0].goalId,'R-S');
  assert.ok(run.warnings.some(w=>w.code==='EMPTY_GRAB'&&w.t===800));
  const released=run.frames[6];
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
  const run=await simulate(route([[0,'OPEN'],[10,'CLOSED'],[30,'OPEN'],[40,'CLOSED'],[60,'OPEN']],true,true));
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
  for(const frame of input.frames)frame.height=20;
  const run=await simulate(input);
  assert.equal(run.physics.interactionMode,'physics');assert.equal(run.placements.length,0);
  assert.equal(run.frames.at(-1).held,null);
  assert.ok(run.warnings.some(w=>w.code==='EMPTY_GRAB'));
});
test('same-timestamp commands are processed in order and assisted replay is deterministic',async()=>{
  const input=route([[0,'OPEN'],[10,'CLOSED'],[25,'OPEN'],[25,'CLOSED']]);
  const a=await simulate(structuredClone(input)),b=await simulate(structuredClone(input));
  assert.equal(a.placements.length,1);assert.equal(a.frames.at(-1).held,null);
  assert.deepEqual(a.objectStates,b.objectStates);assert.deepEqual(a.placements,b.placements);
});
