import * as THREE from 'three';
import {GLTFLoader} from 'three/addons/loaders/GLTFLoader.js';
import {ConvexGeometry} from 'three/addons/geometries/ConvexGeometry.js';

let assetPromise;
async function assets(){
  if(!assetPromise)assetPromise=Promise.all([
    fetch('/web/assets/robot.glb').then(r=>{if(!r.ok)throw Error('Robot CAD missing');return r.arrayBuffer();}),
    fetch('/web/assets/robot-collision.json').then(r=>{if(!r.ok)throw Error('Robot collision model missing');return r.json();})
  ]).catch(e=>{assetPromise=null;throw e;});
  return assetPromise;
}
export async function createRobotModel(){
  const [bytes,model]=await assets(),gltf=await new GLTFLoader().parseAsync(bytes,'');
  const group=new THREE.Group(),registration=new THREE.Group(),cad=gltf.scene;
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
  const origin=new THREE.Mesh(new THREE.SphereGeometry(.18,12,8),new THREE.MeshBasicMaterial({color:0x80efff,depthTest:false}));
  origin.position.z=.15;origin.renderOrder=20;group.add(origin);
  group.add(new THREE.ArrowHelper(new THREE.Vector3(0,1,0),new THREE.Vector3(0,0,3.2),4,0x80efff,1,.6));
  return {group,model,showContacts(contacts,wireframe,nonblocking=new Set()){
    for(const [id,{fill,wire,part}]of overlays){
      const hit=contacts.has(id),ignored=nonblocking.has(id);fill.visible=hit||ignored;wire.visible=wireframe||hit||ignored;
      fill.material.color.setHex(hit?0xff2424:0xffad32);
      wire.material.color.setHex(hit?0xff3434:ignored?0xffad32:part.category==='aligner'?0xffb44d:0x68d4e7);
    }
  }};
}
