// Derive render registration and independent occupied-material collision proxies.
// Run after convert_step.py. Never reads/writes firmware or robot calibration.
import fs from 'node:fs';
import path from 'node:path';
import {fileURLToPath} from 'node:url';
import * as THREE from 'three';
import {GLTFLoader} from 'three/addons/loaders/GLTFLoader.js';
const dir=path.resolve(path.dirname(fileURLToPath(import.meta.url)),'../web/assets');
const metadata=JSON.parse(fs.readFileSync(path.join(dir,'robot.parts.json')));
const bytes=fs.readFileSync(path.join(dir,'robot.glb'));
const gltf=await new GLTFLoader().parseAsync(bytes.buffer.slice(bytes.byteOffset,bytes.byteOffset+bytes.byteLength),'');
const cad=gltf.scene;
cad.rotation.x=Math.PI/2;cad.scale.setScalar(1/.0254);cad.updateMatrixWorld(true);
const wheelParts=metadata.parts.filter(p=>p.name.includes('2.75')&&p.name.includes('Omni'));
if(wheelParts.length!==6)throw Error(`Expected six drive wheels, found ${wheelParts.length}`);
const floorCadIn=Math.min(...wheelParts.map(p=>p.boundsMm[2]/25.4));
const originCadIn=[1,0,floorCadIn]; // User-confirmed +1 inch AWAY from rear aligner; floor projection.
const transform=([x,y,z])=>[-y,x-originCadIn[0],z-originCadIn[2]];
const round=v=>+v.toFixed(7);
const colliders=[];
const bounds=new THREE.Box3(),removed=[],removedToggle=[];let retainedMeshes=0,triangles=0;
const ignorePart=name=>/^(Cup Half|Pin Half|Cup \d|Pin \d)/i.test(name.replaceAll('_',' '));
const meshWorldVertices=mesh=>{
  const attr=mesh.geometry.attributes.position,p=new THREE.Vector3(),out=[];
  for(let i=0;i<attr.count;i++){p.fromBufferAttribute(attr,i).applyMatrix4(mesh.matrixWorld);out.push(p.toArray());}
  return out;
};
// Merge adjacent COPLANAR triangles only when the union is convex. Holes and
// the concave intake opening stay empty; never hull the complete aligner.
function convexPolygons(tris){
  const key=p=>`${round(p[0])},${round(p[1])}`;
  let polygons=tris.map(t=>t.map(p=>({p,key:key(p)})));
  const cross=(a,b,c)=>(b.p[0]-a.p[0])*(c.p[1]-b.p[1])-(b.p[1]-a.p[1])*(c.p[0]-b.p[0]);
  const ccw=p=>p.reduce((s,a,i)=>{const b=p[(i+1)%p.length];return s+a.p[0]*b.p[1]-b.p[0]*a.p[1];},0);
  polygons.forEach(p=>{if(ccw(p)<0)p.reverse();});
  for(let changed=true;changed;){
    changed=false;const edges=new Map();
    outer:for(let i=0;i<polygons.length;i++){
      const a=polygons[i];
      for(let e=0;e<a.length;e++){
        const u=a[e].key,v=a[(e+1)%a.length].key,other=edges.get(`${v}|${u}`);
        if(other){
          const [j,f]=other,b=polygons[j];
          const join=[...a.slice(e+1),...a.slice(0,e+1),...Array.from({length:b.length-2},(_,k)=>b[(f+2+k)%b.length])];
          if(join.every((p,k)=>cross(p,join[(k+1)%join.length],join[(k+2)%join.length])>=-1e-9)){
            // Drop redundant points on straight edges to keep convex queries small.
            const clean=join.filter((p,k)=>Math.abs(cross(join[(k+join.length-1)%join.length],p,join[(k+1)%join.length]))>1e-9);
            if(clean.length>=3){polygons[j]=clean;polygons.splice(i,1);changed=true;break outer;}
          }
        }
        edges.set(`${u}|${v}`,[i,e]);
      }
    }
  }
  return polygons.map(p=>p.map(v=>v.p));
}
let alignerHalves=0,alignerTriangles=0,alignerArea=0;
cad.traverse(mesh=>{
  if(!mesh.isMesh)return;
  let parent=mesh,excluded=false,toggle=false;
  while(parent){
    if(ignorePart(parent.name))excluded=true;
    if(parent.name.replaceAll('_',' ')==='Roller - Main')toggle=true;
    parent=parent.parent;
  }
  if(excluded){removed.push(mesh.name);return;}
  if(toggle){removedToggle.push(mesh.name);return;}
  retainedMeshes++;triangles+=(mesh.geometry.index?.count??mesh.geometry.attributes.position.count)/3;
  const box=new THREE.Box3().setFromObject(mesh);
  // Geometric check against the two screenshot-identified Part 1 plates.
  const aligner=mesh.name.startsWith('Part_1')&&box.min.x<-7.28&&box.max.x< -4.33&&box.max.z<.37&&box.min.z>.29;
  for(const x of [box.min.x,box.max.x])for(const y of [box.min.y,box.max.y])for(const z of [box.min.z,box.max.z])bounds.expandByPoint(new THREE.Vector3(...transform([x,y,z])));
  if(!aligner)return;
  alignerHalves++;
  const vertices=meshWorldVertices(mesh),idx=mesh.geometry.index,top=[];
  for(let i=0;i<idx.count;i+=3){
    const t=[0,1,2].map(k=>vertices[idx.getX(i+k)]);
    if(t.every(p=>Math.abs(p[2]-box.max.z)<1e-5)){
      const area=Math.abs((t[1][0]-t[0][0])*(t[2][1]-t[0][1])-(t[1][1]-t[0][1])*(t[2][0]-t[0][0]))/2;
      if(area>1e-10){top.push(t);alignerArea+=area;}
    }
  }
  alignerTriangles+=top.length;
  for(const [i,poly]of convexPolygons(top).entries()){
    const verts=[];for(const z of [box.min.z,box.max.z])for(const p of poly)verts.push(...transform([p[0],p[1],z]).map(round));
    colliders.push({id:`aligner-${alignerHalves}-${i}`,category:'aligner',type:'convex',vertices:verts,source:mesh.name});
  }
});
if(alignerHalves!==2)throw Error(`Expected two aligner plates, found ${alignerHalves}`);
// Conservative low-chassis boxes. Preserve the gap between rails; no all-body hull.
const chassisIds=['0:1:1:58:14','0:1:1:112:8','0:1:1:58:28','0:1:1:112:17',
  '0:1:1:1:52','0:1:1:1:93','0:1:1:58:13','0:1:1:112:2',
  '0:1:1:81:8','0:1:1:81:14','0:1:1:115:10','0:1:1:115:11'];
const chassisParts=metadata.parts.filter(p=>chassisIds.includes(p.id)||(/Smart Motor/.test(p.name)&&p.boundsMm[5]<80));
if(!chassisIds.every(id=>chassisParts.some(p=>p.id===id)))throw Error('Missing specified chassis part');
for(const part of chassisParts){
  const b=part.boundsMm.map(v=>v/25.4),a=transform(b.slice(0,3)),c=transform(b.slice(3));
  colliders.push({id:`chassis-${part.id}`,category:'drivetrain',type:'box',source:part.name,
    center:a.map((v,i)=>round((v+c[i])/2)),size:a.map((v,i)=>round(Math.abs(v-c[i])))});
}
for(const part of wheelParts){
  const b=part.boundsMm.map(v=>v/25.4),cx=(b[0]+b[3])/2,cz=(b[2]+b[5])/2,r=(b[5]-b[2])/2,vertices=[];
  // Cylinder axis = CAD Y = robot X. Rollers approximated by 24-sided tire envelope.
  for(const y of [b[1],b[4]])for(let i=0;i<24;i++){const a=i*Math.PI/12;vertices.push(...transform([cx+r*Math.cos(a),y,cz+r*Math.sin(a)]).map(round));}
  colliders.push({id:`wheel-${part.id}`,category:'drivetrain',type:'convex',vertices,source:part.name});
}
const result={schema:1,units:'inches',sourceName:metadata.sourceName,sourceSha256:metadata.sourceSha256,
  originCadIn,registration:'CAD +X is forward; CAD +Z is up; robot right is CAD -Y. Odom is 1 inch in CAD +X from CAD origin, with no sideways offset. Z zero at drive-wheel bottoms.',
  geometryStatus:'CAD surface tessellation; conservative chassis proxies and convex-decomposed aligner. Static assembly, no rigging or collision response.',
  bounds:{min:bounds.min.toArray().map(round),max:bounds.max.toArray().map(round)},
  retainedMeshes,triangles,excludedReferenceMeshes:removed.length,excludedToggleMeshes:removedToggle.length,
  hiddenAssemblyParts:['Roller - Main'],alignerHalves,alignerTriangles,alignerAreaIn2:alignerArea,
  colliders};
fs.writeFileSync(path.join(dir,'robot-collision.json'),JSON.stringify(result));
console.log(JSON.stringify({retainedMeshes,triangles,excludedReferenceMeshes:removed.length,originCadIn,
  alignerTriangles,alignerConvexPieces:colliders.filter(p=>p.category==='aligner').length,colliders:colliders.length,bounds:result.bounds},null,2));
