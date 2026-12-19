import test from 'node:test';
import assert from 'node:assert/strict';
import {makeField,dimensions,seatedPinCenter} from '../field.mjs';
import {configureGoalStacks,goalStackLayout} from '../stacks.mjs';
import {simulate} from '../physics.mjs';
import {defaultStartingPins} from '../web/field-settings.mjs';

test('bottom pin enters the goal depression and its chamfer meets the rim',()=>{
  for(const goal of makeField('skills').goals) {
    const center=seatedPinCenter(goal),rimLocal=goal.height-center;
    assert.ok(center-dimensions.pinHeight/2<goal.height);
    assert.ok(center-dimensions.pinHeight/2>=0);
    const radius=1.175+(rimLocal+.32)/.16*(1.58-1.175);
    assert.ok(Math.abs(radius-dimensions.goalOpening/2)<1e-10);
  }
});
test('Skills starts with empty goals and intact field pieces, then scores onto level one',async()=>{
  const input=trace('R-W');
  input.settings.firstGoalId='R-W';
  input.settings.firstGoalStartingPins=defaultStartingPins('skills');
  const run=await simulate(input);
  assert.equal(run.field.scoringSetup.startingPins,0);
  assert.deepEqual(run.frames[0].goalContents,{});
  assert.deepEqual(run.objectIds,makeField('skills').objects.map(o=>o.id));
  assert.equal(run.placements[0].level,1);
  assert.equal(run.frames.at(-1).goalContents['R-W'].length,2);
});
test('custom first goal begins with exactly four protected pins, topmost a pin',()=>{
  for(const preset of ['skills','match']) {
    const field=makeField(preset);
    configureGoalStacks(field,{firstGoalId:'N-S',firstGoalStartingPins:4});
    const goal=field.goals.find(g=>g.id==='N-S');
    const pins=field.objects.filter(o=>o.initialGoalId==='N-S').sort((a,b)=>a.z-b.z);
    assert.equal(pins.length,4);assert.ok(pins.every(o=>o.kind==='pin'&&o.preScored));
    assert.equal(pins.at(-1).kind,'pin');
    assert.equal(pins[0].z,seatedPinCenter(goal));
    assert.equal(pins[3].z-pins[0].z,3*dimensions.pinHeight);
  }
});
test('first goal cup then pin; second goal retains pin then cup',()=>{
  const field=makeField('skills');configureGoalStacks(field,{firstGoalId:'N-S',firstGoalStartingPins:4});
  const combo=[{id:'P',kind:'pin'},{id:'C',kind:'cup'}];
  const first=goalStackLayout(field.goals.find(g=>g.id==='N-S'),4,combo);
  const second=goalStackLayout(field.goals.find(g=>g.id==='N-E'),0,combo);
  assert.deepEqual(first.map(p=>p.object.kind),['cup','pin']);
  assert.ok(first[0].z<first[1].z);
  assert.deepEqual(second.map(p=>p.object.kind),['pin','cup']);
  assert.ok(second[0].z<second[1].z);
  assert.equal(second[0].z,seatedPinCenter(field.goals.find(g=>g.id==='N-E')));
});
function trace(goalId) {
  const field=makeField('skills'),goal=field.goals.find(g=>g.id===goalId);
  const pickup=field.objects.find(o=>o.id==='CUP-2');
  return {settings:{preset:'skills',routeOffsetY:0,gripOffsetZ:0,gripOffsetMeasured:true,
    captureRadius:2,captureHalfHeight:2,preload:'none',interactionMode:'nearest-combo',scoreRadius:6,
    firstGoalId:'N-S',firstGoalStartingPins:4},config:{bottomHeightIn:3.8,initialClawClosed:true},motions:[],
    events:[[0,'OPEN'],[5,'CLOSED'],[10,'OPEN']].map(([t,state])=>({type:'claw',t,state,line:1})),
    frames:[0,5,10,15].map(t=>{
      const target=t<=5?pickup:goal,height=t<=5?3.8:12;
      return {t,x:target.x,y:target.y+9,heading:0,height,targetHeight:height,line:1,clawClosed:t===5};
    })};
}
test('recorded first-goal placement preserves initial pins and places new cup below new pin',async()=>{
  const run=await simulate(trace('N-S'));
  assert.equal(run.frames[0].goalContents['N-S'].length,4);
  assert.equal(run.frames[0].placedCount,0,'starting pieces are not new scoring events');
  const initial=run.field.objects.filter(o=>o.initialGoalId==='N-S');
  const grasp=run.events.find(e=>e.type==='grasp');
  assert.deepEqual(grasp.objectIds,['CUP-2','PIN-2']);
  assert.ok(grasp.objectIds.every(id=>!initial.some(o=>o.id===id)));
  const placement=run.placements[0];
  assert.equal(placement.comboOrder,'cup-pin');assert.equal(placement.level,5);
  const index=id=>run.objectIds.indexOf(id),last=run.objectStates.at(-1);
  const [cup,pin]=placement.bottomToTop;
  assert.ok(last[index(cup)][2]<last[index(pin)][2]);
  for(const object of initial)assert.ok(Math.abs(last[index(object.id)][2]-object.z)<.001);
  assert.equal(run.frames.at(-1).goalContents['N-S'].length,6);
});
test('recorded second-goal bottom pin is seated and remains below the cup',async()=>{
  const run=await simulate(trace('N-E')),placement=run.placements[0];
  const [pin,cup]=placement.bottomToTop,goal=run.field.goals.find(g=>g.id==='N-E');
  const last=run.objectStates.at(-1),z=id=>last[run.objectIds.indexOf(id)][2];
  assert.equal(placement.comboOrder,'pin-cup');
  assert.ok(z(pin)<z(cup));assert.ok(Math.abs(z(pin)-seatedPinCenter(goal))<.001);
});
