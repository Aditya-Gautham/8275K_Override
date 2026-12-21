import * as THREE from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import {createRobotModel} from './robot-model.mjs';

// Keep the CAD at the origin. Moving a world-locked, fading reference grid
// underneath it avoids floating-point jitter on long runs in the empty space.
function practiceFloor() {
  const material = new THREE.ShaderMaterial({
    uniforms: {travel:{value:new THREE.Vector2()}, yaw:{value:0}},
    transparent:true, depthWrite:false,
    vertexShader:`
      varying vec2 p;
      void main(){
        p=position.xy;
        gl_Position=projectionMatrix*modelViewMatrix*vec4(position,1.);
      }`,
    fragmentShader:`
      varying vec2 p;
      uniform vec2 travel;
      uniform float yaw;
      void main(){
        vec2 world=p+travel;
        vec2 grid=abs(fract(world/12.+.5)-.5)*12.;
        vec2 width=max(fwidth(world),vec2(.001));
        vec2 line=1.-smoothstep(vec2(0.),width*1.1,grid);
        float ink=max(line.x,line.y);
        float plusSign=ink*(1.-smoothstep(.4,.68,max(grid.x,grid.y)));
        float fade=1.-smoothstep(13.,78.,length(p));
        vec2 local=mat2(cos(yaw),sin(yaw),-sin(yaw),cos(yaw))*p;
        vec2 box=abs(local)-vec2(6.,6.4);
        float d=length(max(box,vec2(0.)))+min(max(box.x,box.y),0.);
        float shade=.45*(1.-smoothstep(-1.,5.,d))+.36*(1.-smoothstep(-.2,1.45,d));
        float pointer=abs(local.y-12.5+abs(local.x)*.47);
        float nose=(1.-smoothstep(.08,.19,pointer))*(1.-smoothstep(1.3,1.45,abs(local.x)));
        float a=(.145*ink+.25*plusSign)*fade;
        vec3 rgb=mix(vec3(.45,.60,.68),vec3(.018,.033,.048),shade/(a+shade+.0001));
        gl_FragColor=vec4(mix(rgb,vec3(.34,.88,.77),nose),max(nose*.88,a+shade));
      }`,
  });
  const plane = new THREE.Mesh(new THREE.PlaneGeometry(180,180),material);
  plane.position.z=-.045;
  plane.renderOrder=-1;
  return plane;
}

export async function createDriverView(container, run, invalidate, onOrbit) {
  const robot=await createRobotModel(run,{driver:true});
  const scene=new THREE.Scene(), floor=practiceFloor();
  const camera=new THREE.PerspectiveCamera(36,1,.1,500);
  camera.up.set(0,0,1);
  const renderer=new THREE.WebGLRenderer({alpha:true,antialias:true});
  renderer.setPixelRatio(Math.min(devicePixelRatio,2));
  renderer.domElement.setAttribute('aria-label','Live driver CAD. Drag to orbit, scroll to zoom.');
  container.appendChild(renderer.domElement);
  const controls=new OrbitControls(camera,renderer.domElement);
  controls.enablePan=false;
  controls.maxPolarAngle=Math.PI*.495;
  controls.mouseButtons.RIGHT=THREE.MOUSE.ROTATE;
  controls.addEventListener('change',invalidate);
  let sideLock=false;
  controls.addEventListener('start',()=>{
    sideLock=false;
    onOrbit();
  });
  renderer.domElement.addEventListener('contextmenu',e=>e.preventDefault());
  const sky=new THREE.HemisphereLight(0xf2faff,0xa5b1bd,1.9);
  sky.position.set(0,0,1);
  const key=new THREE.DirectionalLight(0xfff7e9,2.45);
  key.position.set(-70,-95,160);
  const edge=new THREE.DirectionalLight(0xb3e3ff,1.8);
  edge.position.set(85,95,65);
  scene.add(sky,key,edge,robot.group,floor);
  let view='orbit', previousRadius=0, previousYaw=0;
  const directions={orbit:[-1,-.77,.61],side:[-1,0,.075],top:[0,-.0001,1]};
  function resize() {
    const w=container.clientWidth,h=container.clientHeight;
    if(!w||!h)return;
    renderer.setSize(w,h,false);
    camera.aspect=w/h;
    camera.updateProjectionMatrix();
    invalidate();
  }
  function preset(name){
    view=name;
    sideLock=name==='side';
    previousRadius=0;
    invalidate();
  }
  function frame(lift,yaw){
    const top=17.7+lift;
    const center=top*.44;
    const halfH=view==='top'?16:Math.max(15,top*.565+(view==='side'?2:4.8));
    const radius=Math.max(halfH,15.8/camera.aspect)/Math.tan(camera.fov*Math.PI/360)+4+
      (view==='top'?lift*.22:0);
    if(!previousRadius) {
      camera.position.fromArray(directions[view]).normalize().multiplyScalar(radius);
      if(sideLock)camera.position.applyAxisAngle(camera.up,-yaw);
    } else {
      camera.position.sub(controls.target).multiplyScalar(radius/previousRadius);
      if(sideLock)camera.position.applyAxisAngle(camera.up,previousYaw-yaw);
    }
    previousYaw=yaw;
    camera.position.z+=center;
    controls.target.set(0,0,center);
    controls.minDistance=radius*.27;
    controls.maxDistance=radius*3;
    previousRadius=radius;
    controls.update();
  }
  function render(state){
    const yaw=state.heading*Math.PI/180;
    robot.group.rotation.z=-yaw;
    robot.updateDriver(state);
    floor.material.uniforms.travel.value.set(state.x%12,state.y%12);
    floor.material.uniforms.yaw.value=yaw;
    frame(Math.max(0,state.height-run.config.bottomHeightIn),yaw);
    renderer.render(scene,camera);
  }
  function dispose(){
    controls.dispose();
    scene.traverse(obj=>{
      obj.geometry?.dispose();
      if(obj.isInstancedMesh)obj.dispose();
      for (const m of [].concat(obj.material??[])){m.map?.dispose();m.dispose();}
    });
    renderer.dispose();
    renderer.domElement.remove();
  }
  resize();
  return {render,resize,preset,dispose};
}
