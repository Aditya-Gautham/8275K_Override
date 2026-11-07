import test from 'node:test';
import assert from 'node:assert/strict';
import RAPIER from '@dimforge/rapier3d-compat/rapier.es.js';
import {makeField} from '../field.mjs';
import {buildWorld,addObject,graspPoint,simulate} from '../physics.mjs';
await RAPIER.init();
const M=.0254;
test('dimensioned field anchors and distinct Skills setup',()=>{
  const f=makeField('match'),s=makeField('skills');
  assert.equal(f.goals.length,9);assert.equal(f.goals.find(g=>g.id==='CENTER').height,8.77);
  assert.equal(f.goals.find(g=>g.id==='R-S').x,-23.545);
  assert.equal(f.objects.length-s.objects.length,5);
  assert.equal(f.goals.find(g=>g.id==='R-S').y,-47.095);
});
test('rear offset, yaw sign and route transform apply once',()=>{
  const s={routeOffsetY:-48,gripOffsetZ:-2};
  const p=graspPoint({x:0,y:0,heading:90,height:12},s,3.8);
  assert.ok(Math.abs(p.x+9)<1e-8);assert.ok(Math.abs(p.y+48)<1e-8);assert.equal(p.z,10);
});
test('free pin falls and rests on floor, no robot collision body',()=>{
  const f=makeField('sandbox');f.objects=[];const world=buildWorld(f);
  assert.equal(world.bodies.len(),6); // floor + four walls + one goal; no robot.
  const {body}=addObject(world,{kind:'pin',x:20,y:0,z:25,heading:0});
  for(let i=0;i<700;i++)world.step();
  // A dropped pin may tip over; do not falsely require it to stay vertical.
  assert.ok(body.translation().z/M>1.2 && body.translation().z/M<3.5);
  assert.ok(Math.hypot(...Object.values(body.linvel()))<.01,'pin comes to rest');
  world.free();
});
test('goal opening is genuinely hollow',()=>{
  const world=buildWorld(makeField('sandbox'));
  const body=world.createRigidBody(RAPIER.RigidBodyDesc.dynamic().setTranslation(0,24*M,12*M).setCcdEnabled(true));
  world.createCollider(RAPIER.ColliderDesc.ball(.4*M),body);
  for(let i=0;i<600;i++)world.step();
  assert.ok(body.translation().z/M<.6,'small ball must fall through goal opening to floor');world.free();
});
test('cup is hollow and objects contact rather than merge',()=>{
  const world=buildWorld(makeField('sandbox'));
  addObject(world,{kind:'cup',x:20,y:0,z:3.25,heading:0});
  const b=world.createRigidBody(RAPIER.RigidBodyDesc.dynamic().setTranslation(20*M,0,12*M).setCcdEnabled(true));
  world.createCollider(RAPIER.ColliderDesc.ball(.3*M),b);
  for(let i=0;i<500;i++)world.step();
  assert.ok(b.translation().z/M<.5,'small ball passes through cup throat');world.free();
});
const trace=()=>({settings:{preset:'sandbox',routeOffsetY:0,gripOffsetZ:0,gripOffsetMeasured:true,captureRadius:2,captureHalfHeight:2,preload:'pin'},
  config:{bottomHeightIn:3.8},source:'fixture',motions:[],events:[],frames:Array.from({length:401},(_,i)=>({t:i*5,x:0,y:9,heading:0,height:12,targetHeight:12,line:1,clawClosed:i<100}))});
test('release preserves dynamic physics and deterministic playback',async()=>{
  const a=await simulate(trace()),b=await simulate(trace());
  assert.deepEqual(a.objectStates,b.objectStates);
  assert.equal(a.objectStates.length,401);assert.ok(a.events.some(e=>e.type==='release'));
  const preload=a.objectIds.indexOf('PRELOAD');
  assert.ok(a.objectStates.at(-1)[preload][2]<10,'released object must fall');
  assert.equal(a.frames.at(-1).held,null);
});
