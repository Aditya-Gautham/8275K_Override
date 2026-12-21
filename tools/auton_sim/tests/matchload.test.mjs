import test from 'node:test';
import assert from 'node:assert/strict';
import {simulate} from '../physics.mjs';
import {makeField,dimensions} from '../field.mjs';
import {nearestGoal,matchloadCombo} from '../interactions.mjs';
import {RobotCollisionPreview} from '../web/robot-collisions.mjs';
import {playbackIssues} from '../web/warnings.mjs';
import {motionCue} from '../web/telemetry.mjs';

const field=makeField('skills',90),loader=field.loaders[0];
const kind=(run,id)=>run.field.objects.find(o=>o.id===id).kind;
const at=(run,t,id)=>run.objectStates[run.frames.findIndex(f=>f.t===t)][run.objectIds.indexOf(id)];
const feeds=run=>run.events.filter(e=>e.type==='matchload');
const near=(a,b)=>assert.ok(Math.abs(a-b)<.001,`${a} != ${b}`);

// Each row specifies elapsed ms, grip XY, optional claw command, carriage height.
// A stopped wrist at 6 in puts the grip at 3.25 in. Include a second close
// before leaving and a visible interval for the next load to enter the chute.
function trace(rows){
  let closed=false;
  const events=[],frames=rows.map(([t,p,state,height=6],i)=>{
    if(state){
      closed=state==='CLOSED';
      events.push({t,type:'claw',state,line:i+1});
    }
    return {t,x:p.x,y:p.y+9,heading:0,height,targetHeight:height,line:i+1,clawClosed:closed};
  });
  return {settings:{preset:'skills',fieldRotationDeg:90,routeOffsetY:0,gripOffsetZ:-2.75,
    captureRadius:2,captureHalfHeight:2,preload:'none',interactionMode:'nearest-combo',scoreRadius:6,
    firstGoalId:field.goals[1].id,firstGoalStartingPins:0},
    config:{bottomHeightIn:6,initialClawClosed:false},motions:[],events,frames};
}

function route(cycles=3){
  return trace(Array.from({length:cycles},(_,i)=>{
    const t=i*600,goal=field.goals[i];
    return [[t,loader],[t+10,loader,'CLOSED'],[t+15,loader,'CLOSED'],
      [t+155,loader],[t+160,{...loader,y:loader.y+3}],
      [t+165,{...loader,y:loader.y+6}],[t+315,goal,null,12],
      [t+350,goal,'OPEN',12],[t+465,goal],[t+595,loader]];
  }).flat());
}

test('rotated loaders stage one pin first, then upright cup-under-pin units',()=>{
  for(const rotation of [0,90,180,270]){
    const station=makeField('skills',rotation).loaders[0];
    assert.equal(nearestGoal([station],{x:station.x+2,y:station.y},2)?.goal.id,station.id);
    assert.equal(nearestGoal([station],{x:station.x+2.01,y:station.y},2),null);
    const first=matchloadCombo(station,1,dimensions),pair=matchloadCombo(station,2,dimensions);
    assert.deepEqual(first.map(o=>o.kind),['pin']);
    assert.deepEqual(pair.map(o=>o.kind),['cup','pin']);
    assert.ok([...first,...pair].every(o=>o.x===station.x&&o.y===station.y&&o.sourceLoaderId===station.id));
    near(first[0].z,3.25);near(pair[0].z,3.25);near(pair[1].z-pair[0].z,dimensions.comboPitch);
  }
});

test('pre-staged IDs move from loader to jaws and retain order on either type of goal',async()=>{
  const run=await simulate(route()),stock=run.field.loaderSupplies,loads=feeds(run);
  assert.equal(run.physics.matchloadSupply,'staged');
  assert.equal(run.physics.matchloadCount,3);
  assert.equal(stock.length,3);assert.equal(loads.length,3);assert.equal(run.placements.length,3);
  assert.deepEqual(run.objectIds,[...field.objects.map(o=>o.id),...stock.flatMap(s=>s.objectIds)]);
  assert.equal(new Set(run.objectIds).size,field.objects.length+5);
  for(const [i,load] of loads.entries()){
    const ids=stock[i].objectIds,placement=run.placements[i];
    assert.equal(load.state,'COLLECTED');
    assert.equal(load.loaderId,loader.id);
    assert.deepEqual(load.objectIds,ids);
    assert.deepEqual(ids.map(id=>kind(run,id)),i?['cup','pin']:['pin']);
    assert.deepEqual(run.frames.find(f=>f.t===load.t).heldIds,ids);
    assert.deepEqual(placement.bottomToTop,ids);
    assert.equal(placement.goalId,field.goals[i].id);
    assert.equal(placement.comboOrder,i?'cup-pin':'pin');
    for(const [j,id] of ids.entries()){
      const before=at(run,load.t-10,id);
      near(before[0],loader.x);near(before[1],loader.y);near(before[2],3.25+j*dimensions.comboPitch);
      assert.deepEqual(at(run,load.t,id),before,'the grip must not spawn a replacement');
      const carried=at(run,load.t+305,id);
      near(carried[0],field.goals[i].x);near(carried[1],field.goals[i].y);
      near(carried[2],12-2.75+j*dimensions.comboPitch);
    }
    if(i)assert.ok(at(run,placement.t,ids[0])[2]<at(run,placement.t,ids[1])[2]);
  }
});

test('next unit stays absent until grip clears the loader, then descends before capture; replay is deterministic',async()=>{
  const input=route(2),poses=input.frames.map(f=>[f.x,f.y,f.heading,f.height]);
  const a=await simulate(structuredClone(input)),b=await simulate(structuredClone(input));
  assert.deepEqual(a.frames.map(f=>[f.x,f.y,f.heading,f.height]),poses);
  assert.deepEqual(feeds(a),feeds(b));
  assert.deepEqual(a.field.loaderSupplies,b.field.loaderSupplies);
  assert.ok(a.objectStates.every(s=>s.length===a.objectIds.length));
  const [first,next]=a.field.loaderSupplies;
  assert.equal(first.startMs,0);assert.equal(first.readyAtMs,0);
  assert.equal(next.startMs,165);assert.ok(next.readyAtMs<feeds(a)[1].t);
  for(const id of next.objectIds){
    const k=a.objectIds.indexOf(id);
    assert.deepEqual(a.objectStates.map(s=>s[k]),b.objectStates.map(s=>s[k]));
    assert.ok(a.frames.every((f,i)=>f.t>=next.startMs||a.objectStates[i][k]===null));
    assert.ok(at(a,165,id)[2]>at(a,315,id)[2]);
    assert.ok(at(a,315,id)[2]>at(a,465,id)[2]);
  }
});

test('two misses and a duplicate close do not advance the loader; opening in place cannot refill it',async()=>{
  const far={...loader,x:loader.x+2.01};
  const run=await simulate(trace([[0,loader],[5,far,'CLOSED'],[7,loader,'CLOSED'],[10,far,'OPEN'],
    [15,loader,'CLOSED',8.01],[20,loader,'OPEN'],[25,loader,'CLOSED'],[30,loader,'CLOSED'],
    [35,loader,'OPEN'],[40,loader,'CLOSED']]));
  assert.equal(run.field.loaderSupplies.length,1);assert.equal(run.physics.matchloadCount,1);
  assert.deepEqual(feeds(run).map(e=>e.t),[25]);
  assert.deepEqual(run.frames[0].heldIds,[]);
  assert.ok(run.warnings.some(w=>w.code==='EMPTY_GRAB'&&w.t===5));
  assert.ok(run.warnings.some(w=>w.code==='EMPTY_GRAB'&&w.t===15));
  assert.deepEqual(run.frames.at(-1).heldIds,[]);
  assert.deepEqual(feeds(run)[0].objectIds.map(id=>kind(run,id)),['pin']);
});

test('contact physics never stages assisted inventory or collects from the loader',async()=>{
  const physical=route(1);physical.settings.interactionMode='physics';
  const run=await simulate(physical);
  assert.equal(run.physics.matchloadSupply,'none');
  assert.equal(run.field.loaderSupplies.length,0);assert.equal(run.physics.matchloadCount,0);
  assert.deepEqual(feeds(run),[]);
  assert.ok(!run.field.objects.some(o=>o.sourceLoaderId));
});

function dockTrace(separation,exit='EARLY_EXIT'){
  const atDistance=distance=>({...loader,y:loader.y+distance});
  const input=trace([[0,atDistance(8)],[10,atDistance(8),'CLOSED'],
    [75,atDistance(4)],[90,atDistance(separation)],[100,atDistance(separation)],
    [130,atDistance(6)],[150,atDistance(9),'OPEN']]);
  input.config.initialClawClosed=true;
  input.events[0].intent='INTAKE';
  input.motions=[{kind:'DOCK',start:10,end:100,exit,line:3,dockGapMm:196},
    {kind:'POINT',start:130,end:150,exit:'SMALL_SETTLE',line:7}];
  input.complete=true;
  return input;
}

test('P10 docking intake picks up only after the moving grip reaches staged stock',async()=>{
  const input=dockTrace(1.5),run=await simulate(input);
  const [load]=feeds(run);
  assert.equal(run.events.find(e=>e.intent==='INTAKE').t,10,'display the actual command at its original time');
  assert.equal(load.t,90);
  assert.equal(run.frames[1].heldIds.length,0);
  assert.deepEqual(load.objectIds.map(id=>kind(run,id)),['pin']);
  assert.deepEqual(at(run,load.t,load.objectIds[0]),at(run,75,load.objectIds[0]));
  assert.ok(!playbackIssues(run).some(w=>w.code==='MATCHLOAD_REACH'));
  assert.equal(motionCue(run.motions[0],90),'P10 DOCK · line 3 · RUNNING');
  assert.equal(motionCue(run.motions[0],100),'P10 DOCK · line 3 · 196 mm sim · RANGE REACHED');
});

test('range completion is not pickup proof; out-of-reach, stopped and failed approaches do not collect',async()=>{
  const miss=await simulate(dockTrace(2.4));
  assert.deepEqual(feeds(miss),[]);
  assert.ok(playbackIssues(miss).some(w=>w.code==='MATCHLOAD_REACH'&&w.line===3&&w.text.includes('2.40 in')));
  const stopped=dockTrace(1.5);
  stopped.events.splice(1,0,{t:75,type:'claw-stop',line:4});
  for(const input of [stopped,dockTrace(1.5,'SENSOR_FAULT')]) {
    const run=await simulate(input);
    assert.deepEqual(feeds(run),[]);
    assert.equal(run.field.loaderSupplies.length,0);
  }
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
