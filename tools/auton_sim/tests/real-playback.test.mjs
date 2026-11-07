import test from 'node:test';
import assert from 'node:assert/strict';
import {snapshot,newSession,validateSession,editLabel,comparison,hasLabels,sameRun,sameVideo,csv,title} from '../web/real-playback-model.mjs';
const run={routine:'test',sourceSha256:'abc',buildHash:'def',complete:true,settings:{driveScale:1},motions:[
  {id:1,line:10,kind:'POINT',target:[4,0,0],forwards:true,start:0,end:1500,timeoutMs:2000,exit:'SMALL_SETTLE'},
  {id:2,line:11,kind:'TURN',target:[0,0,90],start:1500,end:2250,timeoutMs:1000,exit:'TIMEOUT'}]};
function trial(){const s=newSession(snapshot(run));s.video={name:'synthetic.mp4',size:1024,lastModified:1,duration:10};return s;}
test('snapshot preserves ordered repeated motions, selectors, timeouts and provenance',()=>{
  const s=trial();assert.deepEqual(validateSession(s),s);assert.equal(hasLabels(s),false);
  assert.equal(s.sim.motions[1].exit,'TIMEOUT');assert.equal(s.sim.buildHash,'def');
  assert.equal(sameRun(s.sim,snapshot({...run,buildHash:'changed'})),false);
  assert.equal(sameRun(s.sim,snapshot({...run,settings:{driveScale:.75}})),false);
  assert.equal(sameRun(s.sim,snapshot(run)),true);
});
test('real duration uses video-relative seconds, sim uses milliseconds',()=>{
  let s=trial();s=editLabel(s,0,{start:2});s=editLabel(s,0,{end:4.25});
  assert.deepEqual(comparison(s.sim.motions[0],s.labels[0]),{sim:1.5,real:2.25,delta:.75});
  assert.equal(hasLabels(s),true);assert.equal(s.labels[1].start,null);assert.equal(s.labels[0].outcome,'unknown');
});
test('invalid, reversed, zero-duration and out-of-video marks are rejected without mutation',()=>{
  const s=trial(),before=structuredClone(s);
  for(const patch of [{start:-1},{start:NaN},{start:Infinity},{end:1},{start:2,end:2},{start:3,end:2},{start:2,end:11}])
    assert.throws(()=>editLabel(s,0,patch));
  assert.deepEqual(s,before);assert.throws(()=>editLabel(s,-1,{start:0}));
});
test('sequence order prevents overlapping labels, including editing a previous move',()=>{
  let s=editLabel(trial(),0,{start:1,end:2});s=editLabel(s,1,{start:2,end:3});
  assert.throws(()=>editLabel(s,1,{start:1.9}));assert.throws(()=>editLabel(s,0,{end:2.1}));
  assert.equal(editLabel(s,1,{start:2.5}).labels[1].start,2.5);
});
test('skipped/partial readings stay unknown, not false zeros or inferred success',()=>{
  let s=editLabel(trial(),0,{skipped:true});assert.deepEqual(comparison(s.sim.motions[0],s.labels[0]),{sim:1.5,real:null,delta:null});
  s=editLabel(s,1,{start:3});assert.equal(comparison(s.sim.motions[1],s.labels[1]).real,null);
  assert.throws(()=>editLabel(s,0,{start:1}));
});
test('JSON round-trip preserves trial, restores snapshot and validates corruption',()=>{
  const s=editLabel(trial(),0,{start:0,end:2,outcome:'good'});assert.deepEqual(validateSession(JSON.parse(JSON.stringify(s))),s);
  for(const bad of [{},{...s,schema:'old'},{...s,labels:[]},{...s,video:null},
      {...s,labels:[{start:0,end:1,outcome:'invented',skipped:false},s.labels[1]]}])assert.throws(()=>validateSession(bad));
  const bad=structuredClone(s);bad.sim.motions[1].id=1;assert.throws(()=>validateSession(bad));
});
test('video identity requires name size and modified time, not filename alone',()=>{
  const v=trial().video;assert.equal(sameVideo(v,{...v}),true);
  for(const value of [null,{...v,size:2048},{...v,lastModified:2},{...v,name:'other.mp4'}])assert.equal(sameVideo(v,value),false);
});
test('CSV includes blank unknowns, actual comparison, escapes names and formula text',()=>{
  const s=editLabel(trial(),0,{start:1,end:3});s.video.name='=test,"clip".mp4';const out=csv(s);
  assert.match(out,/"2","1.5","0.5"/);assert.match(out,/"TIMEOUT","unknown","false"/);
  assert.ok(out.includes('"\'=test,""clip"".mp4"'));assert.match(out,/source_sha256/);
  assert.match(title({...run.motions[0],forwards:false}),/reverse/);
});
