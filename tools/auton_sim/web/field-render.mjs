import {tapeLines} from './route-data.mjs';
import * as THREE from 'three';
import {shellData,goalRadius,goalProfile,pinProfile,cupProfile} from './field-geometry.mjs';

const colors={red:0xe3223d,blue:0x0085e5,yellow:0xfcc521,neutral:0x25292b};
const mat=(color,options={})=>new THREE.MeshStandardMaterial({color,roughness:.65,...options});
const add=(parent,geometry,material,x=0,y=0,z=0)=>{
  const m=new THREE.Mesh(geometry,material);m.position.set(x,y,z);parent.add(m);return m;
};
const box=(p,x,y,z,w,d,h,m)=>add(p,new THREE.BoxGeometry(w,d,h),m,x,y,z);
function shell(p,levels,inner,color,outer,options={}){
  const data=shellData(levels,inner,outer),geometry=new THREE.BufferGeometry();
  geometry.setAttribute('position',new THREE.Float32BufferAttribute(data.positions,3));
  geometry.setIndex(data.indices);geometry.computeVertexNormals();
  return add(p,geometry,mat(color,{side:THREE.DoubleSide,...options}));
}
function rod(p,a,b,r,color){
  const from=new THREE.Vector3(...a),to=new THREE.Vector3(...b),delta=to.clone().sub(from);
  const m=add(p,new THREE.CylinderGeometry(r,r,delta.length(),8),mat(color));
  m.position.copy(from.add(to).multiplyScalar(.5));m.quaternion.setFromUnitVectors(new THREE.Vector3(0,1,0),delta.normalize());return m;
}
function lathe(p,profile,color){
  const points=[new THREE.Vector2(0,profile[0][0]),...profile.map(([z,r])=>new THREE.Vector2(r,z)),new THREE.Vector2(0,profile.at(-1)[0])];
  const m=add(p,new THREE.LatheGeometry(points,48),mat(color));m.rotation.x=Math.PI/2;return m;
}

export function renderGoal(goal,d){
  const p=new THREE.Group(),base=goal.height-d.lowGoalHeight;
  // The neutral goal riser is a square plinth; the central bore remains open.
  if(base>0){
    shell(p,[[0,2.805],[base,2.805]],()=>d.goalOpening/2,0x242729,
      (a,r)=>r/Math.max(Math.abs(Math.cos(a)),Math.abs(Math.sin(a))));
    // Yellow molded reinforcement pattern, visual only; not contact geometry.
    for(let side=0;side<4;side++){
      const face=new THREE.Group();p.add(face);face.rotation.z=side*Math.PI/2;
      const z=base/2,rad=Math.min(base*.34,1.35);
      for(let i=0;i<6;i++){
        const a=i*Math.PI/3,b=(i+1)*Math.PI/3;
        rod(face,[rad*Math.cos(a),-2.815,z+rad*Math.sin(a)],[rad*Math.cos(b),-2.815,z+rad*Math.sin(b)],.025,0xa3a039);
      }
    }
  }
  shell(p,goalProfile(goal.height),()=>d.goalOpening/2,colors[goal.color],(a,r)=>goalRadius(r,a));
  shell(p,[[goal.height-.09,1.40],[goal.height,1.40]],()=>d.goalOpening/2,colors[goal.color]);
  for(let side=0;side<4;side++){
    const face=new THREE.Group();p.add(face);face.rotation.z=side*Math.PI/2;
    for(const s of [-1,1])rod(face,[s*1.10,-2.60,base+.41],[s*.72,-1.75,goal.height-.12],.045,colors[goal.color]);
    // Plain mounting panel, deliberately no fabricated machine-readable AprilTag.
    const panel=box(face,0,-2.18,base+1.50,1.10,.035,1.20,mat(0x34383a));panel.rotation.x=-.28;
  }
  return p;
}

export function renderPiece(o,d){
  const p=new THREE.Group();
  if(o.kind==='cup'){
    // Both open ends and the 2.32-inch waist are preserved. Translucency is
    // deliberately retained for stack inspection; it is not material testing.
    shell(p,cupProfile.filter(v=>v[0]<=.40),(_,r)=>r-d.cupWall,0xc5d3d9,undefined,
      {transparent:true,opacity:.32,depthWrite:false});
    shell(p,cupProfile.filter(v=>v[0]>=-.40),(_,r)=>r-d.cupWall,0x48515b,undefined,
      {transparent:true,opacity:.55,depthWrite:false});
    for(let i=0;i<3;i++){
      const a=i*2*Math.PI/3;
      for(const sign of [-1,1])rod(p,[1.16*Math.cos(a),1.16*Math.sin(a),sign*.4],
        [1.42*Math.cos(a),1.42*Math.sin(a),sign*2.88],.035,0x697880);
    }
  }else{
    const color=colors[o.color]??colors.yellow;
    // Exact assignment of each half is scenario data, not inferred from pose.
    const lower=colors[o.bottomColor??o.color]??color;
    lathe(p,[...pinProfile.filter(v=>v[0]<0),[0,1.58]],lower);
    lathe(p,[[0,1.58],...pinProfile.filter(v=>v[0]>0)],color);
    for(let i=0;i<3;i++){
      const a=i*2*Math.PI/3;
      for(const sign of [-1,1])rod(p,[1.175*Math.cos(a),1.175*Math.sin(a),sign*.44],
        [.70*Math.cos(a),.70*Math.sin(a),sign*2.61],.04,sign>0?color:lower);
    }
  }
  return p;
}

export function renderLoader(l,d){
  const p=new THREE.Group(),color=colors[l.color]??colors.red;
  const steel=mat(0x252b30),glass=mat(0xcad7dd,{transparent:true,opacity:.30,side:THREE.DoubleSide,depthWrite:false});
  const bottom=d.loaderExitHeight,top=l.height,h=top-bottom;
  // +local Y is into the field; wall side is -local Y. Tapered rectangular
  // chute around the published 3.39-in opening, not the old two-inch ring.
  for(const sign of [-1,1]){
    const panel=box(p,sign*1.78,0,(top+bottom)/2,.07,d.loaderDepth,h,glass);panel.rotation.z=sign*.09;
    box(p,sign*1.98,-d.loaderDepth/2+.12,5.925,.12,.20,11.85,steel);
    rod(p,[sign*1.92,-1.75,bottom],[sign*1.62,1.75,bottom],.10,color);
    rod(p,[sign*1.92,-1.75,top],[sign*1.62,1.75,top],.10,color);
  }
  box(p,0,1.77,(top+bottom)/2,3.39,.07,h,glass);
  box(p,0,-1.81,5.925,d.loaderWidth,.12,11.85,steel);
  for(const z of [bottom,top]){
    box(p,0,1.77,z,3.39,.16,.20,mat(color));
    box(p,0,-1.80,z,d.loaderWidth,.16,.20,mat(color));
  }
  // Brackets grip the perimeter; clearance below 3.25 inches remains visible.
  box(p,0,-2.05,11.5,d.loaderWidth,.65,.16,steel);
  p.rotation.z=-(l.heading??0)*Math.PI/180;
  return p;
}

export function renderToggle(t,d){
  const p=new THREE.Group(),axis=d.toggleAxisHeight,half=d.toggleLength/2;
  // Three broad colored faces around a horizontal axle. Rounded cross-section
  // and small end fittings remain visual approximations of the official drawing.
  const section=[[-.90,-.84],[.90,-.84],[0,1.19]];
  for(let i=0;i<3;i++){
    const a=section[i],b=section[(i+1)%3],vertices=[-half,a[0],axis+a[1], half,a[0],axis+a[1], half,b[0],axis+b[1], -half,b[0],axis+b[1]];
    const g=new THREE.BufferGeometry();g.setAttribute('position',new THREE.Float32BufferAttribute(vertices,3));g.setIndex([0,1,2,0,2,3]);g.computeVertexNormals();
    add(p,g,mat([t.color==='red'?colors.blue:colors.red,colors.yellow,colors[t.color]??colors.red][i],{side:THREE.DoubleSide}));
  }
  rod(p,[-half-.45,0,axis],[half+.45,0,axis],.12,0x22272b);
  for(const x of [-half+.6,half-.6])box(p,x,-.30,(axis+10.6)/2,1.25,.35,axis-10.6,mat(0x30383c));
  p.rotation.z=-(t.heading??0)*Math.PI/180;return p;
}

export function renderFloor(field){
  const root=new THREE.Group(),half=field.dimensions.inside/2;
  root.name='plain-24-inch-tiles';
  // Nominal 24-inch tiles, with the outside edges trimmed at the perimeter.
  // One non-overlapping layer: no texture, tape, or nearly coplanar overlays.
  const edges=[-half,-48,-24,0,24,48,half],gap=.08;
  const gray=new THREE.MeshStandardMaterial({color:0x96999b,roughness:1});
  for(let i=0;i<6;i++)for(let j=0;j<6;j++){
    const tile=box(root,(edges[i]+edges[i+1])/2,(edges[j]+edges[j+1])/2,-.15,
      edges[i+1]-edges[i]-gap,edges[j+1]-edges[j]-gap,.3,gray);
    tile.userData.tile={column:i,row:j,nominalSizeIn:24};
  }
  return root;
}

export function renderSurface(field){
  const root=new THREE.Group(),d=field.dimensions,half=d.inside/2,t=d.wallThickness;
  root.add(renderFloor(field));
  // Flat tape is visual only. Offset from tile tops to avoid z-fighting.
  for(const {x,y,u,v,color,width} of tapeLines(field)){
    const tape=add(root,new THREE.PlaneGeometry(Math.hypot(u-x,v-y),width),
      mat(color,{polygonOffset:true,polygonOffsetFactor:-1,polygonOffsetUnits:-2}),
      (x+u)/2,(y+v)/2,.018);
    tape.rotation.z=Math.atan2(v-y,u-x);
  }
  const seams=[-half,-47.095,-23.545,0,23.545,47.095,half];
  // Metal or portable nominal envelope; ribs/fasteners are decorative stand-ins.
  const canvas=document.createElement('canvas');canvas.width=64;canvas.height=32;
  const ctx=canvas.getContext('2d');ctx.fillStyle='#eceeea';ctx.fillRect(0,0,64,32);ctx.fillStyle='#24292b';ctx.fillRect(0,0,32,16);ctx.fillRect(32,16,32,16);
  const tex=new THREE.CanvasTexture(canvas);tex.wrapS=THREE.RepeatWrapping;tex.repeat.set(d.inside/4,1);
  for(let side=0;side<4;side++){
    const wall=new THREE.Group();wall.userData.wall=true;root.add(wall);wall.rotation.z=side*Math.PI/2;
    const y=-half-t/2;
    box(wall,0,y,d.wallHeight/2,d.inside+t,t,d.wallHeight,mat(0xa5adb0,{transparent:true,opacity:.19,depthWrite:false}));
    for(const z of [.2,d.wallHeight-.14])box(wall,0,y,z,d.inside+t,t+.16,.28,mat(0xa9b2b5,{metalness:.55}));
    for(const x of seams)box(wall,x,y,d.wallHeight/2,.45,t+.12,d.wallHeight,mat(0x9aa5aa));
    const strip=add(wall,new THREE.PlaneGeometry(d.inside,2),mat(0xffffff,{map:tex,side:THREE.DoubleSide}),0,-half+.025,d.wallHeight-1.12);strip.rotation.x=Math.PI/2;
  }
  return root;
}
