import * as THREE from 'three';
import {GLTFLoader} from 'three/addons/loaders/GLTFLoader.js';
import {ConvexGeometry} from 'three/addons/geometries/ConvexGeometry.js';

import {createWheelPlayback,createWheelRig} from './wheel-playback.mjs';
import {createFrontHardware} from './front-hardware.mjs';
import {createLiftHardware} from './lift-hardware.mjs';
import {gripHeight,mechanismPlayback} from './mechanism-pose.mjs';
import {clearanceBoxes} from './mechanism-clearance.mjs';

let assetPromise;
async function assets(){
  if(!assetPromise)assetPromise=Promise.all([
    fetch('/web/assets/robot.glb').then(r=>{if(!r.ok)throw Error('Robot CAD missing');return r.arrayBuffer();}),
    fetch('/web/assets/robot-collision.json').then(r=>{if(!r.ok)throw Error('Robot collision model missing');return r.json();})
  ]).catch(e=>{assetPromise=null;throw e;});
  return assetPromise;
}
export async function createRobotModel(run,options){
  const [bytes,model]=await assets(),gltf=await new GLTFLoader().parseAsync(bytes,'');
  return assembleRobot(gltf.scene,model,run,options);
}

export function assembleRobot(cad,model,run,{driver=false}={}){
  const group=new THREE.Group(),registration=new THREE.Group();
  // glTF Y-up/meters -> CAD Z-up/inches -> robot right/forward/up.
  cad.rotation.x=Math.PI/2;cad.scale.setScalar(1/.0254);
  registration.rotation.z=Math.PI/2;
  registration.position.set(model.originCadIn[1],-model.originCadIn[0],-model.originCadIn[2]);
  registration.add(cad);group.add(registration);
  const remove=[];
  cad.traverse(n=>{
    const name=n.name.replaceAll('_',' ');
    if(/^(Cup Half|Pin Half|Cup \d|Pin \d)/i.test(name)||name==='Roller - Main')remove.push(n);
  });
  // Exclude reference pieces and the user-identified long toggle bar. Keep the
  // original STEP/GLB intact; do not remove the independent field toggles.
  remove.forEach(n=>n.removeFromParent());
  // A bare metallic CAD mesh renders black without an HDR environment.
  const scarlet=new THREE.MeshStandardMaterial({color:0xe12036,metalness:.06,roughness:.4});
  const roller=new THREE.MeshStandardMaterial({color:0xc8bfa8,metalness:.02,roughness:.65});
  const brushed=new THREE.MeshStandardMaterial({color:0xc2c8cc,metalness:.34,roughness:.46});
  cad.traverse(n=>{
    if(!n.isMesh)return;
    if(/Aluminum_(C-Channel|Angle|Flat|Bar)/i.test(n.name))n.material=brushed;
    if(/^(36|48)T_.*Gear/.test(n.name)&&n.material.color?.getHexString()!=='999999')n.material=scarlet;
    if(n.name.includes('Omni-Directional_Wheel')&&n.material.color?.getHexString()==='cccccc')n.material=roller;
    for(const material of [].concat(n.material)){
      material.metalness=Math.min(.36,material.metalness??0);
      material.roughness=.52;
    }
  });
  const wheels=driver?createWheelRig(group,cad):createWheelPlayback(group,cad,run);
  const lift=createLiftHardware(group,cad),front=createFrontHardware(group,cad);
  // The empty practice space has no recorded frames, contact meshes or guides.
  if(driver){
    return {group,model,lift,wheelCount:wheels.count,
      updateDriver({height,leftAngle,rightAngle,jawAngle,deployed}){
        const bottom=run.config.bottomHeightIn;
        height=Math.max(bottom,height);
        lift.update({lift:height-bottom,height,gripZ:gripHeight(height,run.settings),jawAngle});
        front.update(deployed);
        wheels.setAngles(leftAngle,rightAngle);
      }
    };
  }
  const sample=mechanismPlayback(run);
  const overlays=new Map();
  for(const part of model.colliders){
    let geometry;
    if(part.type==='box'){
      geometry=new THREE.BoxGeometry(...part.size);geometry.translate(...part.center);
    }else geometry=new ConvexGeometry(Array.from({length:part.vertices.length/3},(_,i)=>new THREE.Vector3(...part.vertices.slice(i*3,i*3+3))));
    const fill=new THREE.Mesh(geometry,new THREE.MeshBasicMaterial({color:0xff2424,transparent:true,opacity:.55,depthWrite:false,depthTest:false}));
    const wire=new THREE.LineSegments(new THREE.EdgesGeometry(geometry),new THREE.LineBasicMaterial({color:part.category==='aligner'?0xffb44d:0x68d4e7,transparent:true,opacity:.65,depthTest:false}));
    fill.renderOrder=15;wire.renderOrder=16;fill.visible=wire.visible=false;group.add(fill,wire);
    fill.userData.overlay=wire.userData.overlay=true;
    overlays.set(part.id,{fill,wire,part});
  }
  // These previews follow the mechanism, never the rigid chassis contact log.
  const box=new THREE.BoxGeometry(1,1,1),edges=new THREE.EdgesGeometry(box);
  const shade=new THREE.MeshBasicMaterial({color:0xffb13f,transparent:true,opacity:.48,depthWrite:false,depthTest:false});
  const stroke=new THREE.LineBasicMaterial({color:0xf5c66c,transparent:true,opacity:.65,depthTest:false});
  const preview=clearanceBoxes(sample(0)).map(part=>{
    const fill=new THREE.Mesh(box,shade),wire=new THREE.LineSegments(edges,stroke);
    fill.renderOrder=15;wire.renderOrder=16;
    for(const o of [fill,wire]){
      o.scale.fromArray(part.size);o.visible=false;o.userData.overlay=true;group.add(o);
    }
    return {fill,wire};
  });
  const origin=new THREE.Mesh(new THREE.SphereGeometry(.18,12,8),new THREE.MeshBasicMaterial({color:0x80efff,depthTest:false}));
  origin.position.z=.15;origin.renderOrder=20;group.add(origin);
  const forward=new THREE.ArrowHelper(new THREE.Vector3(0,1,0),new THREE.Vector3(0,0,3.2),4,0x80efff,1,.6);
  group.add(forward);
  return {group,model,lift,wheelCount:wheels.count,
    update(index){
      const pose=sample(index);
      lift.update(pose);front.update(pose.deployed);wheels.update(index);
      const boxes=clearanceBoxes(pose);
      boxes.forEach((b,i)=>{
        const {fill,wire}=preview[i];
        fill.position.fromArray(b.center);fill.quaternion.fromArray(b.rotation);
        wire.position.copy(fill.position);wire.quaternion.copy(fill.quaternion);
      });
      return boxes;
    },
    guides(visible){origin.visible=forward.visible=visible;},
    showContacts(contacts,wireframe,nonblocking=new Set(),upperHits=new Set()){
    preview.forEach(({fill,wire},i)=>{
      fill.visible=upperHits.has(i);wire.visible=wireframe||fill.visible;
    });
    for(const [id,{fill,wire,part}]of overlays){
      const hit=contacts.has(id),ignored=nonblocking.has(id);fill.visible=hit||ignored;wire.visible=wireframe||hit||ignored;
      fill.material.color.setHex(hit?0xff2424:0xffad32);
      wire.material.color.setHex(hit?0xff3434:ignored?0xffad32:part.category==='aligner'?0xffb44d:0x68d4e7);
    }
  }};
}
