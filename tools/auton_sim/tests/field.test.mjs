import test from 'node:test';
import assert from 'node:assert/strict';
import * as THREE from 'three';
import {makeField,dimensions,rotateFieldPoint} from '../field.mjs';
import {graspPoint} from '../physics.mjs';
import {renderGoal,renderLoader,renderToggle,renderPiece,renderFloor} from '../web/field-render.mjs';
import {goalRadius,shellData,cupProfile} from '../web/field-geometry.mjs';

const near=(a,b,e=1e-6)=>assert.ok(Math.abs(a-b)<e,`${a} != ${b}`);
test('plain floor uses 24-inch gray tiles, trimmed at walls, without overlapping layers',()=>{
  for(const perimeter of ['metal','portable']){
    const f=makeField('skills',90,perimeter),floor=renderFloor(f),half=f.dimensions.inside/2;
    assert.equal(floor.children.length,36);
    const bounds=floor.children.map(tile=>{
      assert.equal(tile.material.map,null);
      assert.equal(tile.material.color.getHex(),0x96999b);
      const b=new THREE.Box3().setFromObject(tile);
      near(b.max.z,0);near(b.min.z,-.3);
      assert.ok(b.min.x>=-half&&b.max.x<=half&&b.min.y>=-half&&b.max.y<=half);
      const {column,row}=tile.userData.tile;
      if(column>0&&column<5){near(b.max.x-b.min.x,23.92,1e-5);near(tile.position.x,-60+24*column);}
      if(row>0&&row<5){near(b.max.y-b.min.y,23.92,1e-5);near(tile.position.y,-60+24*row);}
      return b;
    });
    for(let i=0;i<bounds.length;i++)for(let j=i+1;j<bounds.length;j++)assert.equal(bounds[i].intersectsBox(bounds[j]),false);
  }
});
test('90 CCW brings both RED alliance goals and loader to the unmodified skills route',()=>{
  const f=makeField('skills',90);
  const first=f.goals.find(g=>g.id==='R-W'),second=f.goals.find(g=>g.id==='R-S');
  assert.equal(first.color,'red');near(first.x,23.545);near(first.y,-47.095);near(first.height,3.25);
  near(second.x,47.095);near(second.y,-23.545);
  const loader=f.loaders.find(l=>l.id==='LOADER-R-S');near(loader.x,58.765);near(loader.y,-68.335);near(loader.heading,0);
  const grip=graspPoint({x:31.5,y:0,heading:90,height:12},{routeOffsetY:-48,gripOffsetZ:0});
  assert.ok(Math.hypot(grip.x-first.x,grip.y-first.y)<1.5);
});
test('every field object rotates once, rigid distances and IDs preserved',()=>{
  const original=makeField('match',0),rotated=makeField('match',90);
  for(const key of ['goals','loaders','toggles','objects']){
    assert.equal(original[key].length,rotated[key].length);
    for(let i=0;i<original[key].length;i++){
      const a=original[key][i],b=rotated[key][i];assert.equal(a.id,b.id);near(b.x,-a.y);near(b.y,a.x);
      near(Math.hypot(a.x,a.y),Math.hypot(b.x,b.y));near((b.heading+90)%360,(a.heading??0)%360);
    }
  }
  assert.deepEqual(rotateFieldPoint(2,3,0),{x:2,y:3});assert.deepEqual(rotateFieldPoint(2,3,90),{x:-3,y:2});
});
test('published perimeter variants never move independently dimensioned drawing anchors',()=>{
  const m=makeField('skills',90,'metal'),p=makeField('skills',90,'portable');
  near(m.dimensions.inside,140.5);near(m.dimensions.wallThickness,1.27);near(p.dimensions.inside,140.4);near(p.dimensions.wallHeight,11.54);
  assert.deepEqual(m.goals,p.goals);assert.equal(makeField('sandbox',90).rotationDeg,0);
  assert.throws(()=>makeField('skills',45));assert.throws(()=>makeField('skills',0,'unknown'));
});
test('rounded square matches flat/corner dimensions, bore stays open',()=>{
  near(goalRadius(2.805,0),2.805);near(goalRadius(2.805,Math.PI/4),3.22);
  const data=shellData([[0,2.805],[3.25,1.745]],()=>1.185,(a,r)=>goalRadius(r,a));
  assert.ok(data.positions.every(Number.isFinite));assert.ok(data.indices.every(i=>i>=0&&i<data.positions.length/3));
  for(let i=0;i<data.positions.length;i+=3)assert.ok(Math.hypot(data.positions[i],data.positions[i+1])>=1.184999);
});
test('all visible element meshes are finite and major Z envelopes match the drawings',()=>{
  const f=makeField('skills',90),d=f.dimensions;
  for(const g of f.goals){const mesh=renderGoal(g,d),b=new THREE.Box3().setFromObject(mesh);near(b.min.z,0);near(b.max.z,g.height);}
  for(const kind of ['pin','cup']){
    const mesh=renderPiece({kind,color:'red'},d),b=new THREE.Box3().setFromObject(mesh);
    near(b.max.z-b.min.z,kind==='cup'?6.48:6.5,1e-5);
    mesh.traverse(o=>{if(o.geometry)assert.ok(Array.from(o.geometry.attributes.position.array).every(Number.isFinite));});
  }
  for(const l of f.loaders){const b=new THREE.Box3().setFromObject(renderLoader(l,d));assert.ok(Math.abs(b.max.z-l.height)<.11);}
  for(const t of f.toggles){const b=new THREE.Box3().setFromObject(renderToggle(t,d));near(b.max.z,dimensions.toggleAxisHeight+1.19,1e-5);}
  assert.equal(cupProfile[0][0],-3.24);assert.equal(cupProfile.at(-1)[0],3.24);
});
