import test from 'node:test';
import assert from 'node:assert/strict';
import {simulate} from '../physics.mjs';
import {makeField,dimensions} from '../field.mjs';
import {nearestGoal,matchloadCombo} from '../interactions.mjs';
import {RobotCollisionPreview} from '../web/robot-collisions.mjs';

function route(cycles=4){
  const field=makeField('skills',90),loader=field.loaders[0],goal=field.goals[0];
  const events=[];
  for(let i=0;i<cycles;i++){
    events.push({t:i*40+10,type:'claw',state:'CLOSED',line:10+i});
    events.push({t:i*40+15,type:'claw',state:'CLOSED',line:10+i}); // Already held; no second supply.
    events.push({t:i*40+30,type:'claw',state:'OPEN',line:20+i});
  }
  return {settings:{preset:'skills',fieldRotationDeg:90,routeOffsetY:0,gripOffsetZ:0,gripOffsetMeasured:true,
    captureRadius:2,captureHalfHeight:2,preload:'none',interactionMode:'nearest-combo',scoreRadius:6},
    config:{bottomHeightIn:3.8,initialClawClosed:false},motions:[],events,
    frames:Array.from({length:cycles*8},(_,i)=>{
      const t=i*5,p=t%40<20?loader:goal;
      return {t,x:p.x,y:p.y+9,heading:0,height:10,targetHeight:10,line:1,clawClosed:events.filter(e=>e.t<=t).at(-1)?.state==='CLOSED'};
    })};
}
test('rotated loader coordinates and combo seating use the selected field, with finite near-loader radius',()=>{
  for(const rotation of [0,90,180,270]){
    const loader=makeField('skills',rotation).loaders[0];
    assert.equal(nearestGoal([loader],{x:loader.x+2,y:loader.y},2)?.goal.id,loader.id);
    assert.equal(nearestGoal([loader],{x:loader.x+2.01,y:loader.y},2),null);
    const pair=matchloadCombo(loader,1,dimensions,100);
    assert.deepEqual(pair.map(o=>o.kind),['pin','cup']);
    assert.ok(pair.every(o=>o.x===loader.x&&o.y===loader.y&&o.suppliedAtMs===100));
  }
});
test('repeated matchloading supplies distinct pairs, preserves field pieces and always-visible ready stock',async()=>{
  const run=await simulate(route()),feeds=run.events.filter(e=>e.type==='matchload');
  assert.equal(feeds.length,4);assert.equal(run.physics.matchloadCount,4);
  assert.equal(run.placements.length,4);
  assert.equal(new Set(feeds.flatMap(e=>e.objectIds)).size,8);
  assert.ok(run.placements.every(p=>p.objectIds.every(id=>id.startsWith('MATCHLOAD-'))));
  assert.equal(run.field.loaderSupplies.length,4);
  assert.ok(run.field.loaderSupplies.every(s=>s.unlimited&&s.objects.length===2));
  assert.ok(run.field.loaderSupplies.every(s=>s.objects.every(o=>!run.objectIds.includes(o.id))),'ready stock is independent display geometry');
  assert.ok(makeField('skills',90).objects.every(o=>run.objectIds.includes(o.id)));
  assert.equal(run.warnings.filter(w=>['EMPTY_GRAB','SINGLE_PIN','ASSISTED_REACH','MATCHLOADS'].includes(w.code)).length,0);
});
test('future combos are null before supply; supplied identities/poses repeat without changing the route',async()=>{
  const input=route(2),poses=input.frames.map(f=>[f.x,f.y,f.heading,f.height]);
  const a=await simulate(structuredClone(input)),b=await simulate(structuredClone(input));
  assert.deepEqual(a.frames.map(f=>[f.x,f.y,f.heading,f.height]),poses);
  assert.deepEqual(a.events.filter(e=>e.type==='matchload'),b.events.filter(e=>e.type==='matchload'));
  for(const e of a.events.filter(e=>e.type==='matchload'))for(const id of e.objectIds){
    const k=a.objectIds.indexOf(id);
    assert.ok(a.objectStates.every(s=>s.length===a.objectIds.length));
    assert.equal(a.objectStates[0][k],null);
    assert.deepEqual(a.objectStates.map(s=>s[k]),b.objectStates.map(s=>s[k]));
    assert.ok(a.objectStates[a.frames.findIndex(f=>f.t===e.t)][k]?.every(Number.isFinite));
  }
});
test('far-away closes do not draw from loader; contact-physics mode is not silently assisted',async()=>{
  const far=route(1);for(const f of far.frames){f.x=0;f.y=0;}
  const a=await simulate(far);assert.equal(a.physics.matchloadCount,0);
  const physical=route(1);physical.settings.interactionMode='physics';
  const b=await simulate(physical);assert.equal(b.physics.matchloadSupply,'none');
  assert.equal(b.field.loaderSupplies.length,0);assert.equal(b.physics.matchloadCount,0);
});
test('not-yet-supplied objects cannot create current-frame CAD contact highlights',async()=>{
  const field=makeField('sandbox');field.goals=[];
  field.objects=[{id:'future',kind:'pin',x:0,y:0,z:3.27}];
  const model={units:'inches',colliders:[{id:'box',type:'box',size:[2,2,2],center:[0,0,3.27]}]};
  const p=await RobotCollisionPreview.create(field,model),f={x:0,y:0,heading:0};
  try{
    assert.equal(p.update(f,[null],['future'],0).size,0);
    assert.ok(p.update(f,[[0,0,3.27,0,0,0,1]],['future'],0).has('box'));
    assert.equal(p.update(f,[null],['future'],0).size,0);
  }finally{p.dispose();}
});
