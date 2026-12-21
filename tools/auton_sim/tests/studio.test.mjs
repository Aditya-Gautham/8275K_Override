import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import {routeData,contactEpisodes,tapeLines} from '../web/route-data.mjs';
import {clockLabel,contactLabel} from '../web/telemetry.mjs';
import {routeOverlay} from '../web/route-render.mjs';
import {playbackIssues} from '../web/warnings.mjs';
import {makeField} from '../field.mjs';
import {wallFit} from '../robot-geometry.mjs';
import {simulate} from '../physics.mjs';

const cad=JSON.parse(fs.readFileSync(new URL('../web/assets/robot-collision.json',import.meta.url)));
test('path follows the physical body through pauses, odometry resets and the final sample',()=>{
  const frames=[{x:1,y:2},{x:1,y:2,odomX:40},{x:1,y:3},{x:1.5,y:3},{x:1,y:3}];
  const {points,ends}=routeData(frames,-48);
  assert.deepEqual(points,[[1,-46],[1,-45],[1.5,-45],[1,-45]]);
  assert.deepEqual(ends,[0,0,1,2,3]);
  const overlay=routeOverlay(frames,-48);
  for(const i of [4,0,3,1]) {
    overlay.userData.advance(i);
    assert.equal(overlay.children[2].geometry.instanceCount,ends[i]);
  }
  assert.doesNotThrow(()=>routeOverlay(frames.slice(0,1),0));
});
test('one impact is one jump even if several CAD parts touch; separate obstacles are kept',()=>{
  const obstacle=id=>({obstacleId:id});
  const rows=contactEpisodes([{t:10,contacts:[obstacle('wall'),obstacle('wall'),obstacle('goal')]},
    {t:50,contacts:[obstacle('wall')]},{t:170,contacts:[obstacle('wall')]}]);
  assert.deepEqual(rows,[{id:'wall',t:10,end:50},{id:'goal',t:10,end:10},{id:'wall',t:170,end:170}]);
});
test('faults are shown even when no motion started',()=>{
  const warning={t:0,code:'SOURCE',text:'Invalid starting overlap'};
  assert.deepEqual(playbackIssues({warnings:[warning],frames:[{t:0}],complete:false}),[warning]);
});
test('a missed pickup is seekable without surfacing every modeling note',()=>{
  const miss={t:2380,line:8,code:'EMPTY_GRAB',text:'Missed pickup'};
  assert.deepEqual(playbackIssues({complete:true,warnings:[{code:'MODEL'},miss]}),[miss]);
});
test('one timeout shows its contact context without counting two failures',()=>{
  const rows=playbackIssues({complete:true,warnings:[
    {t:500,line:3,code:'MOTION',text:'POINT TIMEOUT; check travel.'},
    {t:500,line:3,code:'CONTACT_TIMEOUT',text:'Contact with R-S.'}]});
  assert.equal(rows.length,1);
  assert.match(rows[0].text,/POINT TIMEOUT.*R-S/);
});
test('seed fit respects heading, perimeter and a six-inch cap; route coordinates remain immutable',()=>{
  const seed=Object.freeze({x:7.8,y:-14.5,heading:215});
  const fit=wallFit(cad,seed,140.5,-48);
  assert.equal(fit.dx,0);assert.ok(Math.abs(fit.dy-1.362)<.001);
  assert.ok(wallFit(cad,seed,140.4,-48).dy>fit.dy);
  assert.deepEqual(wallFit(cad,{x:0,y:0,heading:45},140.5,0),{dx:0,dy:0});
  assert.equal(wallFit(cad,{...seed,y:-70},140.5,-48),null);
});
test('tape rotates with field, not with the route',()=>{
  const a=tapeLines(makeField('match',0)),b=tapeLines(makeField('match',90));
  assert.ok(a.length>10);assert.equal(a.length,b.length);
  for(const [i,p]of a.entries()){
    assert.ok(Math.abs(p.x-b[i].y)<1e-8);assert.ok(Math.abs(p.y+b[i].x)<1e-8);
  }
  assert.equal(tapeLines(makeField('sandbox')).length,0);
});
test('CAD pushes a loose pin only in fixed mode; no change to resolved robot trace',async()=>{
  async function drive(mode) {
    const frames=Array.from({length:401},(_,i)=>({x:5,y:-19+i*.065,t:i*5,heading:0,height:6,clawClosed:false}));
    const result=await simulate({settings:{robotCollisions:mode,routeOffsetY:0,preset:'sandbox',preload:'none',interactionMode:'physics',gripOffsetZ:0},
      config:{bottomHeightIn:6},events:[],frames,motions:[]});
    assert.equal(result.frames.at(-1).y,7);
    assert.ok(result.objectStates.every(row=>row[0].every(Number.isFinite)));
    return Math.hypot(...result.objectStates.at(-1)[0].slice(0,2));
  }
  assert.ok(await drive('off')<1);
  assert.ok(await drive('fixed')>3);
});

test('frame and impact labels preserve 5ms resolution, rollover and wall direction',()=>{
  assert.equal(clockLabel(5),'0:00.005');
  assert.equal(clockLabel(59995),'0:59.995');
  assert.equal(clockLabel(60000),'1:00.000');
  assert.equal(clockLabel(100125),'1:40.125');
  assert.equal(contactLabel('wall-Y--1'),'−Y wall');
  assert.equal(contactLabel('wall-X-1'),'+X wall');
  assert.equal(contactLabel('R-S'),'R-S');
});
