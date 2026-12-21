import test from 'node:test';
import assert from 'node:assert/strict';
import {readFile} from 'node:fs/promises';
import * as THREE from 'three';
import {GLTFLoader} from 'three/addons/loaders/GLTFLoader.js';
import {assembleRobot} from '../web/robot-model.mjs';
import {gripHeight, mechanismPlayback, rig, toggleMount, cascadeMount} from '../web/mechanism-pose.mjs';
import {scanClearance} from '../web/clearance-scan.mjs';
import {dimensions, makeField} from '../field.mjs';

const config={bottomHeightIn:6,initialClawClosed:true,wheelDiameterIn:2.75,trackWidthIn:10.75};
const pose=(t,height,clawClosed=true,togglesDown=true)=>({t,x:0,y:0,heading:0,height,clawClosed,togglesDown,heldIds:[]});
const near=(a,b,tol=1e-6)=>assert.ok(Math.abs(a-b)<tol,a+' != '+b);
// Compare local transforms so hinge travel is allowed but guides cannot spin.
const jawParts=fingers=>fingers.flatMap(({jaw})=>jaw.children.map(part=>{
  part.updateMatrix();
  return part.matrix.clone();
}));
async function loadCad(){
  const asset=n=>readFile(new URL('../web/assets/'+n,import.meta.url));
  const bytes=await asset('robot.glb');
  const {scene}=await new GLTFLoader().parseAsync(bytes.buffer.slice(bytes.byteOffset,bytes.byteOffset+bytes.length),'');
  return {scene,model:JSON.parse(await asset('robot-collision.json'))};
}
test('stroke timing uses recorded times and starts a reversal from the current opening',()=>{
  const frames=[pose(0,3,false),pose(72.5,6,true),pose(145,8,true),pose(230,8,true,false),pose(500,8)];
  const get=mechanismPlayback({frames,config});
  near(get(0).jawAngle,0);near(get(0).height,6);near(get(0).lift,0);
  near(get(1).jawAngle,rig.openAngle/2);near(get(2).jawAngle,rig.openAngle/4);
  near(get(3).jawAngle,0);near(get(3).deployed,1);near(get(4).deployed,0);
  near(get(1).jawAngle,rig.openAngle/2);
});
test('driver and replay center the lowered jaws on an upright pin without moving the carriage reference',async()=>{
  const center=dimensions.pinHeight/2;
  const frames=[pose(0,3),pose(50,6),pose(100,16),{...pose(150,16),grip:[0,-9,15]}];
  const sample=mechanismPlayback({config,frames});
  near(sample(0).gripZ,center);near(sample(0).height,6);
  near(sample(1).gripZ,center);near(sample(2).gripZ,center+10);
  near(sample(3).gripZ,15); // recorded grip takes precedence over the model
  near(gripHeight(6,{gripOffsetZ:0}),6);
  const {scene,model}=await loadCad();
  const robot=assembleRobot(scene,model,{config},{driver:true});
  const brackets=robot.group.getObjectsByProperty('name','Claw drop bracket');
  assert.equal(brackets.length,2);
  for(const i of [0,2,1]){
    robot.updateDriver({height:frames[i].height,leftAngle:0,rightAngle:0,jawAngle:0,deployed:0});
    robot.group.updateMatrixWorld(true);
    const {claw,carriage}=robot.lift;
    near(carriage.position.z,sample(i).height);
    near(claw.position.z,sample(i).gripZ);
    for(const bracket of brackets){
      const bounds=new THREE.Box3().setFromObject(bracket);
      assert.ok(bounds.containsPoint(new THREE.Vector3(bracket.position.x,-5.2,carriage.position.z-.53)));
      assert.ok(bounds.containsPoint(new THREE.Vector3(bracket.position.x,-5.34,claw.position.z)));
    }
  }
});
test('the actual GLB lifts both sides of every stage, follows grip Z and reconstructs the same poses on seek',async()=>{
  const {scene,model}=await loadCad();
  const frames=[pose(0,6),pose(50,6,false),{...pose(250,30,false),grip:[0,-9,28]},pose(500,6),pose(900,6)];
  const saved=structuredClone(frames);
  const robot=assembleRobot(scene,model,{config,frames});
  assert.equal(robot.wheelCount,6);
  const {stages,fingers,carriage,claw}=robot.lift;
  const mats=i=>{
    const boxes=robot.update(i);robot.group.updateMatrixWorld(true);assert.equal(boxes.length,65);
    return stages.flatMap(stage=>stage.channels.map(({node})=>node.matrixWorld.clone()));
  };
  const home=mats(0),closedParts=jawParts(fingers),up=mats(2);
  assert.deepEqual(jawParts(fingers),closedParts);
  assert.equal(home.length,8);
  stages.forEach(({rail,hardware,channels},i)=>{
    assert.equal(channels.length,2);
    near(hardware.position.z,24*rail.fraction);
    for(const j of [2*i,2*i+1]){
      near(up[j].elements[14]-home[j].elements[14],24*rail.fraction);
      for(const k of [12,13])near(up[j].elements[k],home[j].elements[k]);
    }
  });
  near(carriage.position.z,30);near(claw.position.z,28);
  for(const {jaw,side} of fingers)near(jaw.rotation.z,side*rig.openAngle);
  const toggle=robot.group.getObjectByName('Toggle pivot');
  near(toggle.rotation.x,5*Math.PI/180);
  const rails=robot.group.getObjectByName('Fixed toggle diagonals');
  const fixedPose=rails.matrixWorld.clone();
  const shaft=robot.group.getObjectByName('Cascade · twin winding drums');
  near(shaft.position.z,5.06);near(shaft.position.y,.5);
  const center=new THREE.Vector3();
  const driveShaft=scene.getObjectsByProperty('isMesh',true).find(m=>m.name.includes('276-1149'));
  new THREE.Box3().setFromObject(driveShaft).getCenter(center);
  near(center.y,shaft.position.y,.01);near(center.z,shaft.position.z,.01);
  assert.ok(cascadeMount.lowerZ-1.31/2>config.wheelDiameterIn);
  assert.ok(cascadeMount.lowerZ-1.31/2<config.wheelDiameterIn+.25);
  const ram=robot.group.getObjectByName('Toggle actuator');
  const piston=robot.group.getObjectByName('Telescoping piston rod');
  for(const i of [4,1,0,2,3]){
    mats(i);
    assert.deepEqual(rails.matrixWorld,fixedPose);
    const end=ram.localToWorld(new THREE.Vector3(0,piston.position.y+piston.scale.y,0));
    const bar=toggle.localToWorld(new THREE.Vector3(0,toggleMount.tieY,toggleMount.tieZ));
    near(end.distanceTo(bar),0);
  }
  assert.deepEqual(mats(4),home);assert.deepEqual(mats(2),up);
  assert.deepEqual(frames,saved);
});
test('driver CAD is independent of replay and drives both axles, stages, hinged jaws and front arms from live state',async()=>{
  const {scene,model}=await loadCad();
  const run={config:{...config,bottomHeightIn:7},settings:{gripOffsetZ:-1.5}};
  // No frames or collider list: driver mode must not build a replay or contact overlays.
  const robot=assembleRobot(scene,{originCadIn:model.originCadIn},run,{driver:true});
  const rest={height:7,leftAngle:0,rightAngle:0,jawAngle:rig.openAngle,deployed:0};
  robot.updateDriver(rest);
  robot.group.updateMatrixWorld(true);
  const wheels=[];
  robot.group.traverse(node=>{
    assert.ok(!node.userData.overlay && !node.isArrowHelper);
    if(!node.name.startsWith('Wheel_Assembly_'))return;
    const hub=node.children.find(child=>child.name.includes('Omni-Directional_Wheel'));
    const left=hub.getWorldPosition(new THREE.Vector3()).x<0;
    wheels.push({hub,left,initial:hub.quaternion.clone()});
  });
  assert.equal(wheels.length,6);
  assert.equal(wheels.filter(w=>w.left).length,3);
  const openParts=jawParts(robot.lift.fingers);
  const deployed={...rest,height:31,leftAngle:-1.2,rightAngle:0,jawAngle:0,deployed:1};
  robot.updateDriver(deployed);
  for(const {hub,left,initial} of wheels)near(initial.angleTo(hub.quaternion),left?1.2:0);
  const {carriage,claw,fingers,stages}=robot.lift;
  near(carriage.position.z,31);near(claw.position.z,29.5);
  for(const {hardware,rail} of stages)near(hardware.position.z,24*rail.fraction);
  const pivot=robot.group.getObjectByName('Toggle pivot');
  near(pivot.rotation.x,toggleMount.deployed);
  for(const jawAngle of [0,rig.openAngle/2,rig.openAngle]){
    robot.updateDriver({...deployed,jawAngle});
    for(const {jaw,side} of fingers)near(jaw.rotation.z,side*jawAngle);
    assert.deepEqual(jawParts(fingers),openParts);
  }
  robot.updateDriver(rest);
  for(const {hub,initial} of wheels)near(initial.angleTo(hub.quaternion),0);
  for(const {jaw,side} of fingers)near(jaw.rotation.z,side*rig.openAngle);
  near(pivot.rotation.x,toggleMount.stowed);
  near(carriage.position.z,7);near(claw.position.z,5.5);
});
test('upper clearance honors heading, offset and held IDs; contiguous contacts group by obstacle and survive scrubs',async()=>{
  const field=makeField('sandbox');field.loaders=[];field.goals=[];field.toggles=[];
  field.objects=[{kind:'pin',id:'test-pin',x:0,y:0,z:6}];
  // CW 90 rotates the local claw motor (0,-5.83) onto world -X.
  const settings={routeOffsetY:-48};
  const frames=[6,6,6,6,24,6].map((h,i)=>({...pose(i*5,h),heading:90,y:48,heldIds:i===2?['test-pin']:[]}));
  const objectStates=frames.map((_,i)=>[i===0?null:[-5.83,0,6,0,0,0,1]]);
  const run={config,field,frames,objectIds:['test-pin'],objectStates,settings};
  const saved=structuredClone(run);
  const events=await scanClearance(run);
  assert.deepEqual(events.filter(e=>e.pair==='Claw / test-pin').map(e=>[e.t,e.end]),[[5,5],[15,15],[25,25]]);
  assert.deepEqual(run,saved);
  const controller=new AbortController();controller.abort();
  assert.equal(await scanClearance(run,{signal:controller.signal}),null);
});
