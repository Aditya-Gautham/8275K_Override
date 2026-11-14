import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import RAPIER from '@dimforge/rapier3d-compat/rapier.es.js';
import {CollisionWorld} from '../collision-world.mjs';
import {makeField} from '../field.mjs';
const model=JSON.parse(fs.readFileSync(new URL('../web/assets/robot-collision.json',import.meta.url)));
const M=.0254,rad=Math.PI/180;
const settings={preset:'sandbox',routeOffsetY:0,fieldRotationDeg:0,perimeter:'metal'};
function field(){const f=makeField('sandbox');f.goals=[];f.loaders=[];f.toggles=[];f.objects=[];return f;}
function drive(w,start={x:0,y:0,heading:0}){
  let p=start;
  return (dx=0,dy=0,dh=0,dt=5)=>p=w.step({seq:w.sequence+1,t:w.time,dt,x:p.x,y:p.y,heading:p.heading,dx,dy,dh,line:42,motion:1});
}
function probe(w,x,y,z,id='probe',size=.01){
  const b=w.world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(x*M,y*M,z*M));
  b.userData={id,kind:'loader'};
  w.world.createCollider(RAPIER.ColliderDesc.cuboid(size*M,size*M,size*M),b);return b;
}
function insideWalls(w){
  for(const {collider}of w.parts){
    const q=collider.rotation(),p=collider.translation(),s=collider.shape;
    const vertices=s.vertices??[-1,1].flatMap(x=>[-1,1].flatMap(y=>[-1,1].flatMap(z=>
      [x*s.halfExtents.x,y*s.halfExtents.y,z*s.halfExtents.z])));
    for(let i=0;i<vertices.length;i+=3){
      const x=vertices[i],y=vertices[i+1],z=vertices[i+2];
      // Quaternion rotation; collider transform already includes its local pose.
      const tx=2*(q.y*z-q.z*y),ty=2*(q.z*x-q.x*z),tz=2*(q.x*y-q.y*x);
      const wx=(p.x+x+q.w*tx+q.y*tz-q.z*ty)/M,wy=(p.y+y+q.w*ty+q.z*tx-q.x*tz)/M;
      assert.ok(Math.abs(wx)<70.35&&Math.abs(wy)<70.35,`Proxy crossed perimeter: ${wx}, ${wy}`);
    }
  }
}
test('302 shapes share one dynamic planar body; no floor/toggle/loose-object blockers',async()=>{
  const w=await CollisionWorld.create(settings,model,makeField('skills'));
  try{
    w.initialize(-30,0,0);
    assert.equal(w.parts.length,302);assert.equal(w.body.isDynamic(),true);assert.equal(w.body.isCcdEnabled(),true);
    assert.equal(new Set(w.parts.map(p=>p.collider.parent().handle)).size,1);
    w.world.forEachRigidBody(b=>assert.ok(['wall','goal','loader','robot'].includes(b.userData.kind)));
    assert.ok(w.parts.every(p=>p.collider.restitution()===0));
  }finally{w.dispose();}
});
test('free translation/reverse/combined rotation preserve odometry origin, not COM',async()=>{
  const f=field();f.dimensions.inside=2000;
  const w=await CollisionWorld.create(settings,model,f);let x=0,y=0,h=0;
  const step=drive(w);
  try{
    for(let i=0;i<1600;i++){
      const dh=i<400?0:i<1200?.8:-.8,d=(i<800?1:-1)*.2,a=(h+dh/2)*rad;
      const dx=d*Math.sin(a),dy=d*Math.cos(a);x+=dx;y+=dy;h+=dh;
      const p=step(dx,dy,dh);
      assert.ok(Math.hypot(p.x-x,p.y-y)<.1,JSON.stringify({p,x,y}));assert.ok(Math.abs(p.heading-h)<.5);
      assert.equal(p.contacts.length,0);assert.ok(Math.abs(w.body.translation().z)<1e-8);
    }
  }finally{w.dispose();}
});
test('head-on high-speed wall contact blocks, records start/end, and reversing releases',async()=>{
  const w=await CollisionWorld.create(settings,model,field()),step=drive(w,{x:50,y:0,heading:90});
  try{
    let p;for(let i=0;i<300;i++){p=step(.65,0,0);insideWalls(w);assert.ok(p.maxPenetrationIn<.1);}
    assert.ok(w.events.some(e=>e.state==='CONTACT_START'&&e.obstacleId==='wall-X-1'));
    const blocked=p.x;for(let i=0;i<80;i++)p=step(-.3,0,0);
    assert.ok(p.x<blocked-15);assert.ok(w.events.some(e=>e.state==='CONTACT_END'));
    assert.ok(w.events.every(e=>e.line===42&&e.partId&&e.obstacleId));
  }finally{w.dispose();}
});
test('oblique wall sliding, corner and rotation stay inside the perimeter',async()=>{
  const w=await CollisionWorld.create(settings,model,field()),step=drive(w,{x:50,y:45,heading:45});
  try{
    let p;for(let i=0;i<500;i++){p=step(.4,.25,i>250?1:0);insideWalls(w);assert.ok(p.maxPenetrationIn<.1);}
    assert.ok(w.events.length>0);assert.ok(p.y>45,'tangential motion must not be frozen');
  }finally{w.dispose();}
});
test('fast rotation sweeps the thin rear aligner into a narrow obstacle without crossing',async()=>{
  const w=await CollisionWorld.create(settings,model,field()),step=drive(w);
  probe(w,0,-7.5,.4,'thin-probe',.025); // Initially in the opening, not the chassis.
  try{
    for(let i=0;i<120;i++){const p=step(0,0,4);insideWalls(w);assert.ok(p.maxPenetrationIn<.1);}
    assert.ok(w.events.some(e=>e.partId.startsWith('aligner-')),'thin rear aligner must participate during rotation');
  }finally{w.dispose();}
});
test('raised goal and matchloader structures constrain commands',async()=>{
  for(const kind of ['goal','loader']){
    const f=field();if(kind==='goal')f.goals=[{id:'goal-test',x:0,y:25,height:8.77}];
    else f.loaders=[{id:'loader-test',x:0,y:25,height:14.37,heading:0}];
    const w=await CollisionWorld.create(settings,model,f),step=drive(w);
    try{
      let p;for(let i=0;i<160;i++)p=step(0,.35,0);
      assert.ok(w.events.some(e=>e.obstacleId===kind+'-test'));assert.ok(p.y<25);assert.ok(w.maxPenetrationIn<.1);
    }finally{w.dispose();}
  }
});
test('concave aligner opening is retained and invalid starts name part and obstacle',async()=>{
  const w=await CollisionWorld.create(settings,model,field());
  try{probe(w,0,-7.5,.4,'opening');w.initialize(0,0,0);assert.equal(w.parts.length,302);}finally{w.dispose();}
  const blocked=await CollisionWorld.create(settings,model,field());
  try{probe(blocked,4,-7.5,.4,'plate');assert.throws(()=>blocked.initialize(0,0,0),/aligner-.*with plate/);}finally{blocked.dispose();}
});
test('route offset and heading registration are the same as browser CAD; no secret relocation',async()=>{
  const w=await CollisionWorld.create({...settings,routeOffsetY:-48},model,field());
  try{probe(w,2.5,-32,.4,'offset-probe');assert.throws(()=>w.initialize(10,20,90),/offset-probe/);}finally{w.dispose();}
  const wall=await CollisionWorld.create(settings,model,field());
  try{assert.throws(()=>wall.initialize(69,0,0),/Invalid starting overlap: .*wall-X-1/);}finally{wall.dispose();}
});
test('deterministic repeated contact runs; reject nonfinite data and large steps',async()=>{
  const results=[];
  for(let repeat=0;repeat<2;repeat++){
    const w=await CollisionWorld.create(settings,model,field()),step=drive(w,{x:50,y:0,heading:90});
    try{let p;for(let i=0;i<200;i++)p=step(.5,0,.1);results.push({p,events:w.events});}finally{w.dispose();}
  }
  assert.deepEqual(results[0],results[1]);
  const w=await CollisionWorld.create(settings,model,field());
  try{
    const request={seq:1,t:0,dt:5,x:0,y:0,heading:0,dx:0,dy:0,dh:0,line:1,motion:0};
    assert.throws(()=>w.step({...request,dx:NaN}),/Invalid collision step/);
    assert.throws(()=>w.step({...request,dt:10}),/Invalid collision step/);
    w.step(request);assert.throws(()=>w.step({...request,seq:2,t:5,x:3}),/cannot be teleported/);
  }finally{w.dispose();}
});
