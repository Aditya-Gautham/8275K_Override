import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import RAPIER from '@dimforge/rapier3d-compat/rapier.es.js';
import {RobotCollisionPreview} from '../web/robot-collisions.mjs';
import {makeField} from '../field.mjs';
const model=JSON.parse(fs.readFileSync(new URL('../web/assets/robot-collision.json',import.meta.url)));
const close=(a,b,tol=1e-5)=>assert.ok(Math.abs(a-b)<tol,`${a} != ${b}`);
function emptyField(){const f=makeField('sandbox');f.goals=[];f.loaders=[];f.toggles=[];f.objects=[];return f;}
const frame=(x=0,y=0,heading=0)=>({x,y,heading,heldIds:[]});
async function preview(){return RobotCollisionPreview.create(emptyField(),model);}
function obstacle(p,position,id='probe'){
  const body=p.world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(...position.map(v=>v*.0254)));
  body.userData={id,kind:'test'};
  p.world.createCollider(RAPIER.ColliderDesc.cuboid(.005*.0254,.005*.0254,.005*.0254),body);
  return body;
}
test('registration uses user-confirmed +1 CAD X, correct inches, wheel floor and rear aligner',()=>{
  assert.deepEqual(model.originCadIn.slice(0,2),[1,0]);
  const wheels=model.colliders.filter(c=>c.id.startsWith('wheel-'));
  assert.equal(wheels.length,6);
  const z=wheels.flatMap(w=>w.vertices.filter((_,i)=>i%3===2));close(Math.min(...z),0);
  close(Math.max(...z),2.75,.003);
  for(const c of model.colliders.filter(c=>c.category==='aligner')){
    const y=c.vertices.filter((_,i)=>i%3===1);assert.ok(Math.max(...y)<-5);
  }
  assert.equal(model.alignerHalves,2);
  assert.equal(model.excludedReferenceMeshes,12);
});
test('user-identified long toggle bar is excluded, not the aligner or field geometry',()=>{
  assert.deepEqual(model.hiddenAssemblyParts,['Roller - Main']);
  assert.equal(model.excludedToggleMeshes,4);
  assert.ok(model.bounds.max[0]-model.bounds.min[0]<15,'long 27-inch bar must not affect visible bounds');
  assert.equal(model.alignerHalves,2);
  assert.equal(model.colliders.length,302);
  const renderer=fs.readFileSync(new URL('../web/robot-model.mjs',import.meta.url),'utf8');
  assert.ok(renderer.includes("name==='Roller - Main'"));
  assert.ok(makeField('skills').toggles.length>0,'field toggles remain present');
});
test('aligner convex pieces preserve planar area, thickness and convexity',()=>{
  let area=0;
  for(const c of model.colliders.filter(c=>c.category==='aligner')){
    const v=c.vertices,n=v.length/6;let signedArea=0;
    for(let i=0;i<n;i++){
      const j=(i+1)%n,k=(i+2)%n;
      signedArea+=v[i*3]*v[j*3+1]-v[j*3]*v[i*3+1];
      assert.ok((v[j*3]-v[i*3])*(v[k*3+1]-v[j*3+1])-(v[j*3+1]-v[i*3+1])*(v[k*3]-v[j*3])>=-1e-6);
    }
    area+=Math.abs(signedArea)/2;close(v[n*3+2]-v[2],.0625);
  }
  close(area,model.alignerAreaIn2,1e-5);
});
test('compound colliders share one body; concave opening stays empty, plate contacts highlight',async()=>{
  const p=await preview();try{
    assert.equal(new Set(p.parts.map(x=>x.collider.parent().handle)).size,1);
    const b=obstacle(p,[0,-7.5,.4]);
    assert.equal(p.update(frame(),[],[],0).size,0,'concave opening must not be a full hull');
    b.setTranslation({x:4*.0254,y:-7.5*.0254,z:.4*.0254},false);
    const hit=p.update(frame(),[],[],0);assert.ok(hit.size>0);assert.ok([...hit].every(id=>id.startsWith('aligner-')));
  }finally{p.dispose();}
});
test('clockwise pose, translation and route offset apply equally to render/proxies',async()=>{
  const p=await preview();try{
    // Local (4,-7.5) rotated clockwise 90 -> (-7.5,-4), then translated (10,20-48).
    obstacle(p,[2.5,-32,.4]);assert.ok(p.update(frame(10,20,90),[],[],-48).size>0);
    assert.equal(p.update(frame(10,20,0),[],[],-48).size,0);
  }finally{p.dispose();}
});
test('drivetrain rails contact; no filled whole-robot volume or floor false positives',async()=>{
  const p=await preview();try{
    const b=obstacle(p,[0,0,10]);assert.equal(p.update(frame(),[],[],0).size,0);
    const rail=model.colliders.find(c=>c.type==='box');
    b.setTranslation(Object.fromEntries(['x','y','z'].map((axis,i)=>[axis,rail.center[i]*.0254])),false);
    assert.ok(p.update(frame(),[],[],0).has(rail.id));
  }finally{p.dispose();}
});
test('query never mutates frames/telemetry, has no collision history, clears after moving away',async()=>{
  const p=await preview();try{
    obstacle(p,[4,-7.5,.4]);const f=frame(),snapshot=structuredClone(f),states=[];
    assert.ok(p.update(f,states,[],0).size>0);assert.deepEqual(f,snapshot);assert.deepEqual(states,[]);
    assert.equal(p.update(frame(30,30),[],[],0).size,0);
    assert.ok(p.update(f,states,[],0).size>0,'scrubbing recomputes, not replays a history');
    assert.equal(p.contacts,undefined);assert.equal(p.events,undefined);
  }finally{p.dispose();}
});
test('held object contact is excluded without hiding other objects',async()=>{
  const p=await preview();try{
    obstacle(p,[4,-7.5,.4],'held-pin');const f=frame();
    assert.ok(p.update(f,[],[],0).size>0);f.heldIds=['held-pin'];assert.equal(p.update(f,[],[],0).size,0);
    obstacle(p,[-4,-7.5,.4],'another-pin');assert.ok(p.update(f,[],[],0).size>0);
  }finally{p.dispose();}
});
