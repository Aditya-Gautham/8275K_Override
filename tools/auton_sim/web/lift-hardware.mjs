import * as THREE from 'three';
import {mergeGeometries} from 'three/addons/utils/BufferGeometryUtils.js';
import {rig, rails, jawPath, cascadeMount} from './mechanism-pose.mjs';

const PI=Math.PI;
const metal=(color,metalness=.22,roughness=.48)=>new THREE.MeshStandardMaterial({color,metalness,roughness,side:THREE.DoubleSide});
function mount(parent,node,x=0,y=0,z=0){node.position.set(x,y,z);parent.add(node);return node;}
function group(parent,name,...xyz){const g=mount(parent,new THREE.Group(),...xyz);g.name=name;return g;}
function box(p,m,x,y,z,w,d,h){return mount(p,new THREE.Mesh(new THREE.BoxGeometry(w,d,h),m),x,y,z);}
function cylinder(p,m,x,y,z,r,h,axis='z',segments=18){
  const o=mount(p,new THREE.Mesh(new THREE.CylinderGeometry(r,r,h,segments),m),x,y,z);
  if(axis==='x')o.rotation.z=PI/2;
  if(axis==='z')o.rotation.x=PI/2;
  return o;
}
function beam(p,m,a,b,r) {
  const d=new THREE.Vector3(...b).sub(new THREE.Vector3(...a)),mid=new THREE.Vector3(...a).addScaledVector(d,.5);
  const o=cylinder(p,m,...mid.toArray(),r,d.length(),'y',10);
  o.quaternion.setFromUnitVectors(new THREE.Vector3(0,1,0),d.normalize());
}
function plate(p,m,shape,z,h=.08){
  const geo=new THREE.ExtrudeGeometry(shape,{depth:h,bevelEnabled:false,curveSegments:6});
  return mount(p,new THREE.Mesh(geo,m),0,0,z-h/2);
}
function outline(points) {return new THREE.Shape(points.map(([x,y])=>new THREE.Vector2(x,y)));}
function hole(shape,x,y,r){const c=new THREE.Path();c.absarc(x,y,r,0,2*PI);shape.holes.push(c);}

// Consolidate the small fasteners, links and brackets in one draw per finish
// per rigid assembly. Nested moving groups keep their independent transforms.
function batch(p){
  const batches=new Map();
  for(const o of [...p.children]){
    if(!o.isMesh || o.isInstancedMesh)continue;
    o.updateMatrix();
    const geo=o.geometry.index?o.geometry.toNonIndexed():o.geometry;
    geo.applyMatrix4(o.matrix);
    if(!batches.has(o.material))batches.set(o.material,[]);
    batches.get(o.material).push(geo);
    o.removeFromParent();
  }
  for(const [material,geometries] of batches) {
    p.add(new THREE.Mesh(mergeGeometries(geometries),material));
    for(const geo of geometries)geo.dispose();
  }
}

// Perforated web on a half-inch grid, short return flanges above and below.
function channel(p,m,width,y,z){
  const web=outline([[-width/2,-.5],[width/2,-.5],[width/2,.5],[-width/2,.5]]);
  for(let x=-width/2+.25;x<width/2;x+=.5)for(const v of [-.25,.25]){
    const a=.09;
    web.holes.push(outline([[x-a,v-a],[x+a,v-a],[x+a,v+a],[x-a,v+a]]));
  }
  const o=plate(p,m,web,0,.062);
  o.rotation.x=PI/2;o.position.set(0,y,z);
  for(const sign of [-1,1])box(p,m,0,y+.2,z+sign*.47,width,.44,.06);
}

function sprocket(p,m,x,y,z,r,teeth,axis='x'){
  const pts=[];
  for(let i=0;i<teeth;i++)for(const [shift,scale] of [[0,.89],[.22,1],[.57,1],[.8,.89]]){
    const a=2*PI*(i+shift)/teeth;
    pts.push([Math.cos(a)*r*scale,Math.sin(a)*r*scale]);
  }
  const face=outline(pts);hole(face,0,0,.11);
  for(let i=0;i<6;i++)hole(face,r*.58*Math.cos(i*PI/3),r*.58*Math.sin(i*PI/3),r*.15);
  const disc=plate(p,m,face,0,.19);
  if(axis==='x')disc.rotation.y=PI/2;
  disc.position.set(x,y,z);
}

function chainLoop(p,m,x,y,low,high){
  const length=high-low;
  for(const sign of [-1,1]){
    const rail=y+sign*.24;
    box(p,m.black,x,rail,(low+high)/2,.18,.12,length);
    const link=new THREE.InstancedMesh(new THREE.CylinderGeometry(.068,.068,.26,6),m.graphite,Math.floor(length/.25));
    const matrix=new THREE.Matrix4().makeRotationZ(PI/2);
    for(let i=0;i<link.count;i++)link.setMatrixAt(i,matrix.setPosition(x,rail,low+.12+i*.25));
    link.name='Chain rollers';p.add(link);
  }
  for(const z of [low,high]){
    cylinder(p,m.black,x,y,z,.29,.24,'x');
    cylinder(p,m.aluminum,x,y,z,.095,.52,'x');
    cylinder(p,m.ivory,x+Math.sign(x)*.17,y,z,.175,.09,'x');
  }
}

function jawGuide(g,m,x,y,z){
  const hoop=new THREE.Shape();hoop.absarc(0,0,.88,0,2*PI);
  hole(hoop,0,0,.724);
  const rim=plate(g,m.ivory,hoop,z,.15);
  rim.position.x=x;rim.position.y=y;
  cylinder(g,m.ivory,x,y,z,.28,.21);
  for(let i=0;i<3;i++)box(g,m.ivory,x,y,z,1.6,.115,.115).rotation.z=i*PI/3;
  cylinder(g,m.graphite,x,y,z+.12,.115,.08,'z',6);
}

function makeJaw(p,m,side){
  const jaw=group(p,side<0?'Left jaw':'Right jaw',rig.jawPivotX*side,rig.jawPivotY,0);
  // The white guides and spacers are rigid with the jaw; only the hinge moves.
  const points=[[.39,.29],[.88,-.53],[1.01,-1.58],[.87,-2.65],[.57,-3.42],[.04,-4.03],[-.48,-4.31],
    [-.74,-4.27],[-.85,-4.03],[-.71,-3.83],[-.20,-3.61],[.19,-3.18],[.41,-2.48],[.41,-1.87],[.23,-1.49],[-.24,-1.22],[-.47,-.86],[-.53,-.08],[-.31,.34]];
  const face=outline(points.map(([x,y])=>[side*x,y]));
  hole(face,0,0,.145);hole(face,side*.72,-1.79,.09);hole(face,side*.62,-2.59,.09);
  for(const z of [-.89,.89])plate(jaw,m.black,face,z,.105);
  for(const [x,y] of [jawPath[1],jawPath[4],jawPath[5]]) {
    cylinder(jaw,m.graphite,side*x,y,0,.092,2.06);
    for(const z of [-.56,.56])cylinder(jaw,m.ivory,side*x,y,z,.204,.55);
    for(const z of [-.98,.98])cylinder(jaw,m.steel,side*x,y,z,.116,.09,'z',6);
  }
  cylinder(jaw,m.steel,0,0,0,.135,2.42);
  cylinder(jaw,m.red,0,0,-.54,.60,.24);
  const axleX=.68*side,axleY=-1.75;
  cylinder(jaw,m.black,axleX,axleY,1.25,.09,2.78);
  cylinder(jaw,m.ivory,axleX,axleY,1.04,.21,.23);
  jawGuide(jaw,m,axleX,axleY,2.6);
  batch(jaw);
  return {jaw,side};
}

function carriageBridge(g,m){
  channel(g,m.aluminum,7.5,-5.2,-.53);
  for(const side of [-1,1]){
    box(g,m.aluminum,side*3.45,-4.79,-.39,.51,.62,1.86);
    for(const z of [-.95,-.46,.05])cylinder(g,m.steel,side*3.45,-5.14,z,.1,.12,'y',6);
    cylinder(g,m.ivory,side*3.75,-4.30,-.83,.19,.15,'x');
    box(g,m.black,side*2.25,-5.57,-.32,.7,1.1,.52);
  }
}

function clawAssembly(g,m) {
  // Brackets run from the final channel to the jaw hinge shafts. The physical
  // center of the throat stays on the simulator's nine-inch rear grip line.
  for(const z of [-.88,.88]){
    const base=outline([[-2.4,-5.2],[2.4,-5.2],[2.1,-6.29],[1.70,-6.82],[-1.70,-6.82],[-2.1,-6.29]]);
    for(const x of [-1.48,-.54,.54,1.48])hole(base,x,-5.83,.12);
    plate(g,m.graphite,base,z,.118);
  }
  box(g,m.black,0,-5.86,0,2.45,1.13,1.49);
  for(let i=-3;i<=3;i++)box(g,m.graphite,i*.24,-6.44,0,.09,.07,.85);
  for(const side of [-1,1]){
    cylinder(g,m.aluminum,side*1.48,-6.46,.03,.26,2.27);
    sprocket(g,m.red,side*.73,-6.04,-.44,.73,24,'z');
    cylinder(g,m.steel,side*.73,-6.04,0,.095,2.04,'z',6);
    box(g,m.steel,side*1.95,-5.34,0,.19,.49,1.97);
  }
  const fingers=[makeJaw(g,m,-1),makeJaw(g,m,1)];
  batch(g);
  return fingers;
}

function guide(g,m){
  const wing=outline([[-4.27,-4.55],[4.27,-4.55],[4.27,-8.92],[3.98,-9.6],
    [3.44,-8.42],[2.65,-7.35],[2.08,-6.83],[1.18,-6.5],[-1.18,-6.5],
    [-2.08,-6.83],[-2.65,-7.35],[-3.44,-8.42],[-3.98,-9.6],[-4.27,-8.92]]);
  const z=rig.guideAboveCarriage;
  plate(g,m.black,wing,z,.09);
  for(const side of [-1,1]){
    box(g,m.graphite,side*3.69,-6.31,z-.14,.21,4.26,.19);
    cylinder(g,m.graphite,side*3.47,-4.52,z-.3,.19,.52);
    for(const y of [-5,-8.19])cylinder(g,m.steel,side*3.69,y,z+.066,.125,.063,'z',6);
  }
}

function liftStage(p,m,rail){
  const g=group(p,'Lift · '+rail.holes+' holes'),low=rail.low+.35, high=rail.high-.35;
  for(const z of [low,high]){
    cylinder(g,m.graphite,0,rail.y,z,.086,7.65,'x');
    for(const side of [-1,1]){
      cylinder(g,m.black,side*3.12,rail.y,z,.174,.16,'x');
      cylinder(g,m.steel,side*3.81,rail.y,z,.13,.095,'x',6);
    }
  }
  for(const side of [-1,1]){
    if(rail.fraction<1)chainLoop(g,m,side*rig.shaftX,rail.y,low,high);
    const x=side*rig.railX;
    for(const z of [low+.52,high-.52]){
      cylinder(g,m.ivory,x+side*.34,rail.y,z,.16,.155,'x');
      cylinder(g,m.steel,x+side*.42,rail.y,z,.068,.09,'x',6);
    }
    // Guide blocks slide along the *next* stationary channel.
    if(rail.fraction>0){
      box(g,m.graphite,x,rail.y+.5,low+.42,.47,.25,.95);
      cylinder(g,m.ivory,x-side*.34,rail.y+.47,low+.54,.145,.21,'x');
    }
  }
  batch(g);
  return g;
}

function winch(root,m){
  const g=group(root,'Cascade · twin winding drums',0,cascadeMount.y,cascadeMount.upperZ);
  for(const side of [-1,1]){
    const x=side*1.17;
    cylinder(g,m.black,x,0,0,.38,1.42,'x');
    for(let i=0;i<9;i++)cylinder(g,m.graphite,x-.45+i*.112,0,0,.45,.09,'x');
    for(const dx of [-.62,.62]){
      sprocket(g,m.red,x+dx,0,0,1.18,36);
      cylinder(g,m.steel,x+dx,0,0,.194,.29,'x',6);
    }
    for(let i=0;i<4;i++)cylinder(g,m.graphite,x,.77*Math.sin(i*PI/2),.77*Math.cos(i*PI/2),.075,1.32,'x');
    // Fixed fairleads and upper runs, not the electrical harness.
    beam(root,m.black,[x,cascadeMount.y-.39,cascadeMount.upperZ+.19],[side*2.35,-1.05,17.19],.023);
  }
  batch(g);
  return g;
}

function sidePlates(p,m){
  const blue=metal(0x1659b2,.06,.58);
  let letters;
  if(typeof document!=='undefined'){
    const canvas=document.createElement('canvas');canvas.width=512;canvas.height=144;
    const ctx=canvas.getContext('2d');
    ctx.font='bold 108px Arial';ctx.textAlign='center';ctx.textBaseline='middle';
    ctx.fillStyle='#fafafa';ctx.fillText('8275K',256,77);
    const map=new THREE.CanvasTexture(canvas);map.colorSpace=THREE.SRGBColorSpace;
    letters=new THREE.MeshBasicMaterial({map,transparent:true,depthWrite:false});
  }
  for(const s of [-1,1]){
    const g=group(p,'8275K · side plate',s*4.93,-4.5,4.06);
    g.rotation.set(PI/2-.21,0,s*PI/2,'ZXY');
    box(g,blue,0,0,0,4.63,1.28,.091);
    if(letters)mount(g,new THREE.Mesh(new THREE.PlaneGeometry(4.35,1.22),letters),0,0,.052);
    for(const x of [-2.1,2.1])for(const y of [-.44,.44])cylinder(g,m.steel,x,y,.02,.08,.16,'z',6);
    for(const x of [-1.81,1.81])box(g,m.aluminum,x,-.91,-.08,.29,1,.14);
    for(const y of [-6.31,-2.69]){
      beam(p,m.aluminum,[s*4.93,y,3.56],[s*4.48,y,1.47],.115);
      beam(p,m.graphite,[s*4.93,y,3.56],[s*4.05,-3.62,4.24],.081);
    }
    batch(g);
  }
}

// Preserve the source GLB. Only move matched channel nodes and relative
// accessories; scale is applied once by the existing CAD registration group.
export function createLiftHardware(root,cad){
  const m={aluminum:metal(0xc4cbd1),steel:metal(0x9fa6ac,.45),black:metal(0x181a20,.08),
    graphite:metal(0x33363a,.16),ivory:metal(0xeee6d3,.03),red:metal(0xd71b31,.08)};
  const fixed=group(root,'Cascade · fixed hardware');
  const stages=rails.map(rail=>({rail,hardware:liftStage(root,m,rail),channels:[]}));
  cad.traverse(node=>{
    const name=node.name.replace(/[\s_\u200e\u200f]/g,'');
    const match=name.match(/^1x2x1x(22|28|30|34)AluminumC-Channel\(276-2289\)/);
    if(!match)return;
    const stage=stages.find(row=>row.rail.holes===Number(match[1]));
    stage.channels.push({node,restY:node.position.y});
  });
  const drums=winch(fixed,m);
  sidePlates(fixed,m);batch(fixed);
  const carriage=group(root,'Carriage top'),claw=group(root,'Rear claw');
  carriageBridge(carriage,m);guide(carriage,m);batch(carriage);
  const fingers=clawAssembly(claw,m);
  // The drop brackets connect the final channel web to the two fixed hinge
  // supports. They travel with the carriage, not with the rotating fingers.
  const slides=[-1,1].map(s=>{
    const bracket=box(root,m.aluminum,s*1.95,-5.33,0,.29,.31,1);
    bracket.name='Claw drop bracket';
    return bracket;
  });
  return {stages,carriage,claw,fingers,update({lift,height,gripZ,jawAngle}){
    for(const {rail,hardware,channels} of stages){
      const dz=lift*rail.fraction;
      hardware.position.z=dz;
      for(const {node,restY} of channels)node.position.y=restY+.0254*dz;
    }
    drums.rotation.x=lift/3/.45;
    carriage.position.z=height;
    claw.position.z=gripZ;
    for(const slide of slides){
      const webZ=height-.53;
      slide.position.z=(webZ+gripZ)/2;
      slide.scale.z=Math.abs(webZ-gripZ)+.42;
    }
    for(const {jaw,side} of fingers)jaw.rotation.z=side*jawAngle;
  }};
}
