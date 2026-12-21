import test from 'node:test';
import assert from 'node:assert/strict';
import {cupKnockoverSequences} from '../interactions.mjs';
import {makeField} from '../field.mjs';
import {simulate} from '../physics.mjs';

function trace(goalId='N-E',secondPickup=false) {
  const field=makeField('skills'),goal=field.goals.find(g=>g.id===goalId);
  const first=field.objects.find(o=>o.id==='CUP-8'),second=field.objects.find(o=>o.id==='CUP-6');
  const commands=[[0,'OPEN',1],[5,'CLOSED',1],[10,'OPEN',2],[30,'CLOSED',5],[60,'OPEN',7]];
  if(secondPickup)commands.push([70,'CLOSED',9],[80,'OPEN',10]);
  return {
    source:['void fixture() {','manualClaw.open();','// Knock over top cup: retreat, then ram.',
      'chassis.driveStraight(6, 1000);','manualClaw.close();',
      'chassis.moveToPoint(0, 0, 750, {.forwards=false});','manualClaw.open();','}'].join('\n'),
    settings:{preset:'skills',routeOffsetY:0,gripOffsetZ:0,gripOffsetMeasured:true,
      captureRadius:2,captureHalfHeight:2,preload:'none',interactionMode:'nearest-combo',scoreRadius:6,
      firstGoalId:'N-S',firstGoalStartingPins:4},
    config:{bottomHeightIn:3.8,initialClawClosed:false},
    motions:[{kind:'POINT',line:4,start:10,end:30,forwards:true,exit:'EARLY_EXIT'},
      {kind:'POINT',line:6,start:30,end:60,forwards:false,exit:'EARLY_EXIT'}],
    events:commands.map(([t,state,line])=>({t,state,line,type:'claw'})),
    frames:Array.from({length:21},(_,i)=>{
      const t=i*5,away=t<=10||t>=60?0:t<=30?(t-10)*.3:(60-t)*.2;
      // Compressed command keyframes: align the rear grip over a real stack
      // at each pickup, then raise and carry to the goal before opening.
      const pickup=t<=5?first:secondPickup&&t>60&&t<=70?second:null;
      const target=pickup??goal,height=pickup?3.8:12;
      return {t,x:target.x,y:target.y+9+away,heading:0,height,targetHeight:height,line:1,
        clawClosed:commands.filter(c=>c[0]<=t).at(-1)[1]==='CLOSED'};
    }),
  };
}

test('only the explicitly marked executed retreat/close/reverse/open sequence is matched',()=>{
  const input=trace(),[sequence]=cupKnockoverSequences(input);
  assert.equal(sequence.release.t,10);assert.equal(sequence.close.t,30);assert.equal(sequence.finish.t,60);
  const unmarked=structuredClone(input);unmarked.source=unmarked.source.replace('Knock over top cup','Ordinary pickup');
  assert.deepEqual(cupKnockoverSequences(unmarked),[]);
  const forward=structuredClone(input);forward.motions[1].forwards=true;
  assert.deepEqual(cupKnockoverSequences(forward),[]);
});

test('empty close acquires nothing; removal happens after return, leaving pin and other stacks intact',async()=>{
  const input=trace(),before=input.frames.map(f=>[f.x,f.y,f.heading,f.height,f.clawClosed]);
  const run=await simulate(input),placement=run.placements[0],[pin,cup]=placement.bottomToTop;
  assert.equal(run.events.filter(e=>e.type==='grasp').length,1);
  assert.equal(run.events.filter(e=>e.type==='empty-close').length,1);
  assert.equal(run.placements.length,1);assert.equal(run.physics.matchloadCount,0);
  assert.equal(run.field.objects.find(o=>o.id===cup).kind,'cup');
  const cupIndex=run.objectIds.indexOf(cup),pinIndex=run.objectIds.indexOf(pin);
  for(let i=0;i<run.frames.length;i++) {
    const f=run.frames[i];
    assert.ok(run.objectStates[i][pinIndex]);
    if(f.t>=30)assert.deepEqual(f.heldIds,[]);
    if(f.t<60)assert.ok(run.objectStates[i][cupIndex]);
    else {
      assert.equal(run.objectStates[i][cupIndex],null);
      assert.deepEqual(f.removedIds,[cup]);
      assert.deepEqual(f.goalContents['N-E'],[pin]);
      assert.ok(!f.scoredIds.includes(cup));
    }
    assert.equal(f.goalContents['N-S'].length,4);
  }
  assert.equal(run.events.find(e=>e.type==='cup-knockover').t,60);
  assert.deepEqual(run.frames.map(f=>[f.x,f.y,f.heading,f.height,f.clawClosed]),before);
});

test('future grabs and placements still work and cannot reuse the removed cup',async()=>{
  const input=trace('N-E',true);
  const run=await simulate(input),removed=run.events.find(e=>e.type==='cup-knockover').objectId;
  assert.equal(run.events.filter(e=>e.type==='grasp').length,2);
  assert.equal(run.placements.length,2);
  assert.deepEqual(run.placements.map(p=>p.objectIds),[['CUP-8','PIN-8'],['CUP-6','PIN-6']]);
  assert.ok(!run.placements[1].objectIds.includes(removed));
  assert.equal(run.frames.at(-1).goalContents['N-E'].length,3);
  assert.equal(run.placements[1].level,2); // Remaining pin still occupies its level.
});

test('a pin on top is never removed to reach a buried cup',async()=>{
  const run=await simulate(trace('N-S'));
  assert.equal(run.events.filter(e=>e.type==='cup-knockover').length,0);
  assert.equal(run.events.filter(e=>e.type==='grasp').length,1);
  assert.equal(run.frames.at(-1).goalContents['N-S'].length,6);
  assert.ok(run.warnings.some(w=>w.code==='KNOCKOVER_NO_CUP'));
});

test('timeout or incomplete return cannot claim cup removal, but close remains empty',async()=>{
  for(const failure of ['TIMEOUT','CANCELLED','EXECUTION_FAULT']) {
    const input=trace();input.motions[1].exit=failure;
    const run=await simulate(input);
    assert.equal(run.events.filter(e=>e.type==='grasp').length,1);
    assert.equal(run.events.filter(e=>e.type==='cup-knockover').length,0);
    assert.equal(run.frames.at(-1).goalContents['N-E'].length,2);
  }
  const input=trace();input.events.pop();input.frames=input.frames.filter(f=>f.t<60);
  assert.equal(cupKnockoverSequences(input)[0].finish,null);
});

test('contact mode does not silently apply the illustrative knock-over',async()=>{
  const input=trace();input.settings.interactionMode='physics';
  const run=await simulate(input);
  assert.ok(run.events.every(e=>!['empty-close','cup-knockover'].includes(e.type)));
  assert.ok(run.frames.every(f=>f.removedIds.length===0));
});
