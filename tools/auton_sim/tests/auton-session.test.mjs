import test from 'node:test';
import assert from 'node:assert/strict';
import {fetchSession,simulateRoute,readForm,restoreForm,playbackSourceChanged} from '../web/auton-session.mjs';

const reply=(value,status=200)=>({ok:status===200,status,json:async()=>value});
const fresh=()=>({token:'test-only',routine:'elims',routines:['elims','progSkills'],run:null,
  settings:{preset:'match',fieldRotationDeg:0,fitStart:true}});

test('the first action lists routes without executing the default',async()=>{
  const calls=[];
  const session=await fetchSession(async url=>{calls.push(url);return reply(fresh());});
  assert.deepEqual(calls,['/api/session']);
  assert.equal(session.run,null);
  assert.deepEqual(session.routines,['elims','progSkills']);
});

test('a failed first build allows a different selection on the same session',async()=>{
  const session=fresh(),calls=[];
  const request=async(url,options)=>{
    assert.equal(url,'/api/simulate');
    assert.equal(options.method,'POST');
    assert.equal(options.headers['X-Sim-Token'],session.token);
    const {routine,settings}=JSON.parse(options.body);
    calls.push(routine);
    if(routine==='elims')return reply({error:'Host route compile failed'},400);
    assert.equal(settings.preset,'skills');
    return reply({run:{routine,frames:[{t:0},{t:5}]}});
  };
  await assert.rejects(simulateRoute(session,'elims',session.settings,request),/compile failed/);
  const result=await simulateRoute(session,'progSkills',{preset:'skills'},request);
  assert.deepEqual(calls,['elims','progSkills']);
  assert.equal(result.routine,'progSkills');
  assert.equal(result.frames.length,2);
});

test('reopening an existing server preserves the last session and reports expired tokens',async()=>{
  const current={...fresh(),run:{routine:'progSkills'}};
  const calls=[];
  const session=await fetchSession(async url=>{
    calls.push(url);return url==='/api/session'?reply(null,404):reply(current);
  });
  assert.deepEqual(calls,['/api/session','/api/state']);
  assert.equal(session.run.routine,'progSkills');
  await assert.rejects(simulateRoute(session,'elims',{},async()=>reply(null,403)),/Reload/);
});

test('Solo AWP explains an old backend before sending a build it cannot support',async()=>{
  await assert.rejects(simulateRoute(fresh(),'soloAWP',{},async()=>assert.fail('old server called')),/older simulator/);
});

test('only an explicit quick preview opts out of full physics',async()=>{
  const session={...fresh(),buildStatusSupported:true},settings={robotCollisions:'fixed'},bodies=[];
  const request=async(_,opt)=>{
    bodies.push(JSON.parse(opt.body));
    return reply({run:{frames:[{t:0}]}});
  };
  await simulateRoute(session,'progSkills',settings,request,{preview:true});
  await simulateRoute(session,'progSkills',settings,request);
  assert.deepEqual(bodies,[{routine:'progSkills',settings,preview:true},{routine:'progSkills',settings}]);
  await assert.rejects(simulateRoute(fresh(),'progSkills',settings,request,{preview:true}),/Restart/);
});

test('preview preserves the requested collision settings for the next full run',t=>{
  const controls={robotCollisions:{type:'select-one'},routine:{},rotateField90:{},pending:{}};
  globalThis.document={getElementById:id=>controls[id]};
  t.after(()=>{delete globalThis.document;});
  const state={routine:'progSkills',settings:{robotCollisions:'off'},requestedSettings:{robotCollisions:'fixed'}};
  restoreForm(state);
  assert.deepEqual(readForm(state),{robotCollisions:'fixed'});
});

test('saved-source indicator detects changed contents or a different source file',()=>{
  const run={sourceName:'/copy/a.cpp',sourceSha256:'a'};
  assert.equal(playbackSourceChanged(run,{...run}),false);
  assert.equal(playbackSourceChanged(run,{...run,sourceSha256:'b'}),true);
  assert.equal(playbackSourceChanged(run,{...run,sourceName:'/copy/b.cpp'}),true);
});

test('field rotation stays numeric and options are not written back to the previous run',t=>{
  const state=fresh(),controls={
    fieldRotationDeg:{type:'select-one',value:'90'},
    fitStart:{type:'checkbox',checked:false},preset:{type:'select-one',value:'skills'}
  };
  globalThis.document={getElementById:id=>controls[id]};
  t.after(()=>{delete globalThis.document;});
  assert.deepEqual(readForm(state),{preset:'skills',fieldRotationDeg:90,fitStart:false});
  assert.deepEqual(state.settings,fresh().settings);
});

test('only the legacy unmeasured mount is lowered in the next build form',t=>{
  const controls={routine:{},robotCollisions:{},rotateField90:{},pending:{},gripOffsetZ:{type:'number'}};
  globalThis.document={getElementById:id=>controls[id]};
  t.after(()=>{delete globalThis.document;});
  for(const [supply,measured,offset,expected] of [
    ['unlimited-instant',false,0,-2.75],['unlimited-instant',true,0,0],
    ['unlimited-instant',false,-1,-1],['staged',false,0,0]
  ]){
    const state={...fresh(),settings:{gripOffsetZ:offset,gripOffsetMeasured:measured},physics:{matchloadSupply:supply}};
    restoreForm(state);
    assert.equal(readForm(state).gripOffsetZ,expected);
    assert.equal(state.settings.gripOffsetZ,offset);
  }
});
