import test from 'node:test';
import assert from 'node:assert/strict';
import {deriveMetrics, finitePeak} from '../web/metrics.mjs';

const close=(a,b,tol=1e-7)=>assert.ok(Math.abs(a-b)<tol,`${a} != ${b}`);
const trace=(fn,n=100)=>Array.from({length:n},(_,i)=>({t:i*5,x:0,y:0,heading:0,height:4,...fn(i*5/1000,i)}));

test('startup is unavailable, not a false zero; stationary derivatives become zero',()=>{
  const r=deriveMetrics(trace(()=>({})));
  assert.equal(r[0].rawVx,null);assert.equal(r[19].speed,null);assert.equal(r[20].speed,0);
  assert.equal(r[20].acceleration,null);assert.equal(r[21].acceleration,0);
  assert.equal(finitePeak([], 'speed'), null);
});
test('forward and reverse retain signed components and positive speed',()=>{
  for(const direction of [-1,1]){
    const r=deriveMetrics(trace(t=>({y:direction*12*t}))).at(-1);
    close(r.vy,12*direction);close(r.speed,12);close(r.acceleration,0);close(r.rawVy,12*direction);
  }
});
test('continuous heading across 360 and signed lift motion',()=>{
  const r=deriveMetrics(trace(t=>({heading:350+120*t,height:20-8*t}))).at(-1);
  close(r.angular,120);close(r.liftSpeed,-8);close(r.speed,0);
});
test('constant acceleration uses actual time; rolling velocity has expected half-window delay',()=>{
  const r=deriveMetrics(trace(t=>({x:5*t*t}))).at(-1);
  close(r.acceleration,10);close(r.vx,10*(.495-.05));
});
test('curved motion includes lateral acceleration',()=>{
  const r=deriveMetrics(trace(t=>({x:10*Math.cos(t),y:10*Math.sin(t)}))).at(-1);
  close(r.speed,10,.01);close(r.acceleration,10,.01);
});
test('irregular timestamps interpolate the exact 100 ms boundary',()=>{
  const frames=[];let t=0;
  for(let i=0;i<80;i++){frames.push({t,x:3*t/1000,y:4*t/1000,heading:2*t/1000,height:6});t+=i%2?7:11;}
  const r=deriveMetrics(frames).at(-1);close(r.speed,5);close(r.angular,2);close(r.acceleration,0);
});
test('gaps, duplicate or reversed time reset derivative history',()=>{
  for(const jump of [100,-5,-10]){
    const frames=trace(t=>({x:t*10}),80);
    for(let i=30;i<frames.length;i++){frames[i].t+=jump;frames[i].x=frames[i].t/100;}
    const r=deriveMetrics(frames);
    assert.equal(r[30].speed,null);assert.equal(r[30].acceleration,null);
    assert.equal(r[49].speed,null);close(r[50].speed,10);
  }
});
test('invalid measurements leave gaps per sensor channel and never bridge invalid history',()=>{
  const frames=trace(t=>({x:t*10,height:4+t*2}),80);frames[30].x=NaN;
  const r=deriveMetrics(frames);
  assert.equal(r[30].speed,null);assert.equal(r[31].rawVx,null);assert.equal(r[50].speed,null);
  close(r[30].liftSpeed,2);close(r[51].speed,10);assert.equal(r[51].acceleration,null);
  assert.equal(finitePeak([{speed:null},{speed:NaN},{speed:3}], 'speed'),3);
});
test('short recordings and invalid timestamps never emit NaN or Infinity metrics',()=>{
  const frames=trace(()=>({}),40);frames[12].t=NaN;
  const r=deriveMetrics(frames);
  for(const row of r)for(const [k,v]of Object.entries(row))if(k!=='t')assert.ok(v===null||Number.isFinite(v));
  assert.deepEqual(deriveMetrics([]),[]);assert.equal(deriveMetrics(frames.slice(0,1))[0].speed,null);
  assert.throws(()=>deriveMetrics(frames,{windowMs:0}));
});
