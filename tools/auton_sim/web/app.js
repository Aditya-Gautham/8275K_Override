import * as THREE from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import {deriveMetrics, finitePeak} from './metrics.mjs';
import {createCharts} from './charts.mjs';
import {CanvasRecorder, recordingPlan, containRect, downloadableSize, VIDEO_WIDTH, VIDEO_HEIGHT} from './recording.mjs';
import {renderSurface,renderGoal,renderLoader,renderToggle,renderPiece} from './field-render.mjs';
import {createRobotModel} from './robot-model.mjs';
import {RobotCollisionPreview} from './robot-collisions.mjs';
import {defaultFieldRotation,routineFieldPreset,rotationToggleState,routineFrameSettings,routineLabel} from './field-settings.mjs';
import {createRealPlayback} from './real-playback.mjs';

const realPlayback=createRealPlayback();

const $=id=>document.getElementById(id),escape=s=>String(s).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
// Video review must still work if this browser cannot initialize the 3D renderer.
// Normal workspace handlers replace these once the full simulator has loaded.
document.querySelectorAll('[data-workspace]').forEach(b=>b.onclick=()=>{
  const id=b.dataset.workspace;
  document.querySelectorAll('[data-workspace]').forEach(tab=>{
    const selected=tab.dataset.workspace===id;tab.setAttribute('aria-selected',selected);
    tab.tabIndex=selected?0:-1;$(tab.dataset.workspace).hidden=!selected;
  });
  document.querySelector('footer').hidden=id==='real';if(id!=='real')realPlayback.pause();
});
const initialState=fetch('/api/state').then(r=>{if(!r.ok)throw Error('Unable to load simulator run.');return r.json();}).then(data=>{
  realPlayback.setRun(data.run);$('buildStatus').textContent=`Move list ready · source ${data.run.sourceSha256.slice(0,8)}`;return data;
});
initialState.catch(error=>{$('buildStatus').textContent=error.message;});
const viewport=$('viewport'), scene=new THREE.Scene();scene.background=new THREE.Color('#151e28');
const camera=new THREE.PerspectiveCamera(40,1,.1,1500);camera.up.set(0,0,1);camera.position.set(145,-180,175);
let renderer;
try{renderer=new THREE.WebGLRenderer({antialias:true});}
catch(error){console.warn('3D unavailable; using the same run in 2D Playback.',error);}
if(!renderer){
  const {startPlanPlayback}=await import('./plan-playback.mjs');
  await startPlanPlayback({initialState,realPlayback});
}else{
renderer.setPixelRatio(Math.min(devicePixelRatio,2));renderer.setSize(viewport.clientWidth,viewport.clientHeight);renderer.outputColorSpace=THREE.SRGBColorSpace;viewport.appendChild(renderer.domElement);
const controls=new OrbitControls(camera,renderer.domElement);controls.target.set(0,0,0);controls.enableDamping=false;controls.minDistance=4;controls.maxDistance=650;
controls.mouseButtons={LEFT:null,MIDDLE:THREE.MOUSE.PAN,RIGHT:THREE.MOUSE.ROTATE};
// OrbitControls switches rotate to pan for Ctrl/meta-right; matches Onshape default.
renderer.domElement.addEventListener('contextmenu',e=>e.preventDefault());
scene.add(new THREE.HemisphereLight(0xd4edff,0x29323b,2.2));const sun=new THREE.DirectionalLight(0xffffff,2.4);sun.position.set(-60,-100,150);scene.add(sun);
const stage=new THREE.Group();scene.add(stage);
let run,token,frameIndex=0,playing=false,time=0,last=0,selection='robot',objects=new Map(),pickables=[],robot,gripMarker,ruler,path,carriageMarker;
let metrics=[],charts,workspace='playback';
let robotModel,collisionPreview,contacts=new Set();
// Copy the rendered pixels immediately after WebGL draws. No second camera or FOV approximation.
const videoCanvas=document.createElement('canvas');videoCanvas.width=VIDEO_WIDTH;videoCanvas.height=VIDEO_HEIGHT;
const videoContext=videoCanvas.getContext('2d',{alpha:false});
let videoBlob,videoUrl,videoName,recordEndTimer;
const recording=new CanvasRecorder(videoCanvas,{
  onStopping:()=>{pause();clearTimeout(recordEndTimer);},
  onChange:state=>{
    $('recordStatus').textContent=state.message;$('recordStatus').classList.toggle('error',state.state==='error');
    $('recordSize').textContent=`${(state.bytes/1e6).toFixed(2)} MB`;
    $('recordElapsed').textContent=`${(state.elapsedMs/1000).toFixed(1)} s`;
    $('recordStart').disabled=!run||recording.busy;$('recordCurrent').disabled=!run||recording.busy||frameIndex===run.frames.length-1;
    $('recordStop').disabled=state.state!=='recording';
    $('simulate').disabled=$('apply').disabled=recording.busy;
    $('recordDownload').disabled=recording.busy||!videoBlob;
    document.body.classList.toggle('recordingLive',state.state==='recording');
  },
  onReady:blob=>{
    videoBlob=blob;videoUrl=URL.createObjectURL(blob);
    $('recordPreview').src=videoUrl;$('recordPreview').hidden=false;
  }
});
function clearVideo(){
  $('recordPreview').pause();$('recordPreview').removeAttribute('src');$('recordPreview').load();$('recordPreview').hidden=true;
  if(videoUrl)URL.revokeObjectURL(videoUrl);videoUrl=null;videoBlob=null;$('recordDownload').disabled=true;
}
function copyVideoFrame(){
  const rect=containRect(renderer.domElement.width,renderer.domElement.height);
  videoContext.fillStyle='#000';videoContext.fillRect(0,0,VIDEO_WIDTH,VIDEO_HEIGHT);
  videoContext.drawImage(renderer.domElement,rect.x,rect.y,rect.width,rect.height);
}
function updateRecordingPlan(){
  if(!run)return;
  const plan=recordingPlan(run.frames.at(-1).t,+$('speed').value);
  $('recordPlan').textContent=`720p · up to 30 fps · ${(plan.bitrate/1e6).toFixed(2)} Mbps target for a full run at ${$('speed').value}× · silent video`;
}
function startRecording(fromStart){
  if(!run||recording.busy)return;
  pause();if(fromStart)showFrame(0);
  if(frameIndex===run.frames.length-1)return;
  clearVideo();resizeViewport();controls.update();renderer.render(scene,camera);copyVideoFrame();
  const plan=recordingPlan(run.frames.at(-1).t-time,+$('speed').value);
  videoName=`${run.routine}-${new Date().toISOString().replace(/[:.]/g,'-')}`;
  if(recording.start(plan)){playing=true;last=performance.now();$('play').textContent='Pause';}
}
$('recordStart').onclick=()=>startRecording(true);$('recordCurrent').onclick=()=>startRecording(false);
$('recordStop').onclick=()=>recording.stop();
$('recordDownload').onclick=()=>{
  // Independently re-check the FINAL blob, including container overhead, at download time.
  if(recording.busy||!videoBlob||!downloadableSize(videoBlob.size))return;
  const a=document.createElement('a');a.href=videoUrl;a.download=`${videoName}.${videoBlob.type.includes('mp4')?'mp4':'webm'}`;
  document.body.appendChild(a);a.click();a.remove();
};
$('cameraFov').oninput=()=>{camera.fov=+$('cameraFov').value;camera.updateProjectionMatrix();$('fovValue').textContent=`${camera.fov}°`;};
$('speed').addEventListener('change',updateRecordingPlan);
document.addEventListener('visibilitychange',()=>{if(document.hidden)recording.stop('Browser hidden — partial clip');});
window.addEventListener('pagehide',()=>{recording.stop('Page closed');recording.releaseTracks();if(videoUrl)URL.revokeObjectURL(videoUrl);});
const material=(color,options={})=>new THREE.MeshStandardMaterial({color,roughness:.7,...options});
function mesh(geometry,mat,parent=stage){const m=new THREE.Mesh(geometry,mat);parent.add(m);return m;}
function line(points,color,parent=stage){const m=new THREE.Line(new THREE.BufferGeometry().setFromPoints(points.map(p=>new THREE.Vector3(...p))),new THREE.LineBasicMaterial({color}));parent.add(m);return m;}
function label(text,x,y,z,color='#e8f1f6',size=9){
  const canvas=document.createElement('canvas');canvas.width=512;canvas.height=96;
  const ctx=canvas.getContext('2d');ctx.font='500 44px Arial';ctx.fillStyle=color;ctx.textAlign='center';ctx.textBaseline='middle';ctx.fillText(text,256,48);
  const sprite=new THREE.Sprite(new THREE.SpriteMaterial({map:new THREE.CanvasTexture(canvas),depthTest:false,transparent:true}));sprite.position.set(x,y,z);sprite.scale.set(size*4,size*.75,1);stage.add(sprite);return sprite;
}
function register(group,id){group.traverse(child=>{if(child.isMesh&&!child.userData.overlay){child.userData.id=id;pickables.push(child);}});objects.set(id,group);}
function clearStage(){stage.traverse(o=>{o.geometry?.dispose();if(o.material){const mats=Array.isArray(o.material)?o.material:[o.material];mats.forEach(m=>{m.map?.dispose();m.dispose();});}});stage.clear();objects.clear();pickables=[];}
function buildScene(){
  clearStage();const d=run.field.dimensions,half=d.inside/2;
  stage.add(renderSurface(run.field));
  label('+Y / 0°',0,half+9,1,'#a5c2d4',6);label('+X / 90°',half+13,0,1,'#a5c2d4',6);label('−Y',0,-half-9,1,'#a5c2d4',6);
  for(const g of run.field.goals){const group=renderGoal(g,d);stage.add(group);group.position.set(g.x,g.y,0);
    register(group,g.id);label(g.id,g.x,g.y,g.height+4,'#dde5ed',3.3);}
  for(const l of run.field.loaders){
    const group=renderLoader(l,d);stage.add(group);group.position.set(l.x,l.y,0);
    const supply=run.field.loaderSupplies?.find(s=>s.loaderId===l.id);
    for(const o of supply?.objects??[]){const ready=renderPiece(o,d);ready.position.set(0,0,o.z);group.add(ready);}
    register(group,l.id);
  }
  for(const t of run.field.toggles??[]){const group=renderToggle(t,d);stage.add(group);group.position.set(t.x,t.y,0);register(group,t.id);}
  for(const o of run.field.objects){const group=renderPiece(o,d);stage.add(group);register(group,o.id);}
  if(run.config.dockingEnabled){
    const {dockX:x,dockY:y,dockHalfWidthIn:w}=run.config,fy=y+run.settings.routeOffsetY;
    line([[x-w,fy,.12],[x+w,fy,.12]],0x94f2a1);
    label('DOCK · assumed center stop',x,fy+2,.2,'#94f2a1',2.5);
  }
  robot=robotModel.group;stage.add(robot);register(robot,'robot');
  gripMarker=mesh(new THREE.SphereGeometry(.4,16,12),material(0xffab57,{depthTest:false}));gripMarker.renderOrder=10;
  carriageMarker=mesh(new THREE.BoxGeometry(3,.3,.3),material(0xffd39d));
  ruler=line([[0,0,0],[0,0,1]],0xffbf7a);
  const pts=run.frames.filter((_,i)=>i%4===0).map(f=>[f.x,f.y+run.settings.routeOffsetY,.35]);path=line(pts,0x51cfeb);path.visible=$('trail').checked;
  const items=[['robot','Robot / odometry center'],...run.field.goals.map(g=>[g.id,`${g.color} goal ${g.id}`]),...run.field.loaders.map(g=>[g.id,g.id]),...(run.field.toggles??[]).map(g=>[g.id,g.id]),...run.field.objects.map(g=>[g.id,`${g.kind}: ${g.id}`])];
  $('selection').innerHTML=items.map(([id,name])=>`<option value="${escape(id)}">${escape(name)}</option>`).join('');
  selection=objects.has(selection)?selection:'robot';$('selection').value=selection;
}
const fmt=(n,unit='')=>Number.isFinite(n)?`${n.toFixed(2)}${unit}`:'unknown';
function dl(id,rows){$(id).innerHTML=rows.map(([k,v])=>`<dt>${escape(k)}</dt><dd>${escape(v)}</dd>`).join('');}
function updateInspect(f){
  $('heightNow').textContent=fmt(f.height,' in');$('heightTarget').textContent=`Target ${fmt(f.targetHeight,' in')}`;
  const heldIds=f.heldIds??(f.held?[f.held]:[]),assisted=run.settings.interactionMode==='nearest-combo';
  $('clawNow').textContent=f.clawClosed?'Closed':'Open';$('heldNow').textContent=heldIds.length?`Holding ${heldIds.join(' + ')}`:'No object held';
  dl('robotNow', [['Field position',`${fmt(f.x)}, ${fmt(f.y+run.settings.routeOffsetY)} in`],['Nose heading',fmt(f.heading,'°')],['Lift state',f.liftState],['Claw model',assisted?'Assisted nearest combo':'Contact physics'],['Illustrative placements',assisted?`${f.placedCount??0} · not official points`:'Not evaluated']]);
  if(run.config.dockingEnabled)$('robotNow').insertAdjacentHTML('beforeend',`<dt>Matchloader stop</dt><dd>${f.docked?'CONTACT · assumed guide':'Not in contact'}</dd>`);
  if(run.physics.matchloadSupply==='unlimited-instant')$('robotNow').insertAdjacentHTML('beforeend','<dt>Matchloader supply</dt><dd>Unlimited · instant human refill</dd>');
  if(Number.isFinite(f.odomX)&&Math.hypot(f.odomX-f.x,f.odomY-f.y)>.001)
    $('robotNow').insertAdjacentHTML('beforeend',`<dt>Controller odom (field)</dt><dd>${escape(fmt(f.odomX))}, ${escape(fmt(f.odomY+run.settings.routeOffsetY))} in</dd><dt>Scripted reset offset</dt><dd>${escape(fmt(Math.hypot(f.odomX-f.x,f.odomY-f.y)))} in · no physical teleport</dd>`);
  const g=run.field.goals.find(o=>o.id===selection),o=run.field.objects.find(o=>o.id===selection),l=run.field.loaders.find(o=>o.id===selection),t=run.field.toggles?.find(o=>o.id===selection);
  $('selectionTitle').textContent=selection==='robot'?'Robot center':selection;
  if(selection==='robot'){
    dl('selectionValues',[['Field X',fmt(f.x,' in')],['Field Y',fmt(f.y+run.settings.routeOffsetY,' in')],['Route Y',fmt(f.y,' in')],['Nose heading',fmt(f.heading,'°')],['Robot appearance','Imported colored STEP'],['Contact shapes',`${robotModel.model.colliders.length} · drivetrain + aligner`],['Left / right output',`${fmt(f.left)} / ${fmt(f.right)}`]]);
    $('selectionEvidence').textContent='CAD origin +1 inch away from the rear aligner = odometry origin, no sideways shift. CAD +X is assumed forward. Six wheel bottoms define floor. Static assembly; concave aligner retained. Separate chassis proxies are conservative; holes in rails are not modeled. Red shows recorded blocking contacts with response on; with response off it is only an overlap preview. Orange indicates ignored overlaps, not validated clearance. +X right, +Y forward, heading clockwise from +Y.';
  }else if(g||l||t){const v=g??l??t,contents=(f.goalContents??{})[v.id]??[];
    const count=kind=>contents.filter(id=>run.field.objects.find(o=>o.id===id)?.kind===kind).length;
    dl('selectionValues',[['X',fmt(v.x,' in')],['Y',fmt(v.y,' in')],['Top Z',fmt(v.height,' in')],['Geometry',g?'Rounded-square; 2.37 in bore':l?'Framed loader; 3.25 in lower opening':'25.99 in static toggle bar'],
      ['Field orientation',`${run.field.rotationDeg??0}° CCW; IDs retain drawing names`],
      ...(g?[['Pins in display stack',String(count('pin'))],['Cups in display stack',String(count('cup'))],['Combo order',v.comboOrder==='cup-pin'?'Cup below pin':'Pin below cup']]:[]),
      ...(l&&run.physics.matchloadSupply==='unlimited-instant'?[['Ready combo','Always present · instant human refill']]:[])]);
    $('selectionEvidence').textContent=v.evidence+'. '+(v.source??'');}
  else if(o){const group=objects.get(o.id),p=group.position,present=group.userData.present!==false;dl('selectionValues',[['X',present?fmt(p.x,' in'):'—'],['Y',present?fmt(p.y,' in'):'—'],['Center Z',present?fmt(p.z,' in'):'—'],['State',(f.removedIds??[]).includes(o.id)?'Removed by cup knock-over (illustrative)':!present?'Not supplied yet':heldIds.includes(o.id)?(assisted?'Held (assisted)':'Held (force-limited)'):(f.scoredIds??[]).includes(o.id)?'Placed on goal (illustrative)':'Free / contacts'],['Initial XYZ',`${fmt(o.x)}, ${fmt(o.y)}, ${fmt(o.z)}`]]);$('selectionEvidence').textContent=o.evidence;}
  dl('mechanismValues',[['Carriage-top estimate',fmt(f.height,' in')],['Requested height',fmt(f.targetHeight,' in')],['Physical top marker',fmt(Math.max(run.config.bottomHeightIn,f.height),' in')],['Grip Z',fmt(f.grip[2],' in')+(run.settings.gripOffsetMeasured?'':' · assumed offset')],['Lift command',fmt(f.liftMv/1000,' V')],['Lift request',f.liftState],['Claw command',f.clawClosed?'Closed':'Open'],['Held objects',heldIds.join(' + ')||'None'],['Toggles',f.togglesDown?'Down / deployed':'Up']]);
}
let currentLine=0,currentEvent=-1;
function showFrame(i){
  frameIndex=Math.max(0,Math.min(run.frames.length-1,i));const f=run.frames[frameIndex];time=f.t;
  robot.position.set(f.x,f.y+run.settings.routeOffsetY,0);robot.rotation.z=-f.heading*Math.PI/180;
  gripMarker.position.set(...f.grip);
  // Ruler follows top of carriage, NOT the claw/grip marker.
  const top=Math.max(run.config.bottomHeightIn,f.height);carriageMarker.position.set(f.grip[0],f.grip[1],top);carriageMarker.rotation.z=-f.heading*Math.PI/180;ruler.geometry.dispose();ruler.geometry=new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(f.grip[0],f.grip[1],0),new THREE.Vector3(f.grip[0],f.grip[1],top)]);
  run.objectIds.forEach((id,k)=>{const p=run.objectStates[frameIndex][k],object=objects.get(id);object.userData.present=Boolean(p);object.visible=Boolean(p);if(p){object.position.set(p[0],p[1],p[2]);object.quaternion.set(p[3],p[4],p[5],p[6]);}});
  contacts=collisionPreview.update(f,run.objectStates[frameIndex],run.objectIds,run.settings.routeOffsetY);
  const physical=run.settings.robotCollisions==='fixed';
  if(physical)contacts=new Set((f.contacts??[]).map(c=>c.partId));
  robotModel.showContacts(contacts,$('collisionWireframe').checked,physical?collisionPreview.nonblockingContacts:new Set());
  const categories=new Set(robotModel.model.colliders.filter(p=>contacts.has(p.id)).map(p=>p.category));
  $('collisionNow').textContent=physical?
    (contacts.size?`Blocking contact: ${[...new Set(f.contacts.map(c=>c.obstacleId))].join(', ')} · ${[...categories].join(' + ')}`:'Fixed-field response ON · no blocking contact')+
      (collisionPreview.nonblockingContacts.size?' · orange = nonblocking overlap':''):
    contacts.size?`Overlap now: ${[...categories].join(' + ')} · highlighted red`:'Collision response OFF · no overlap in modeled contact shapes';
  $('collisionNow').classList.toggle('contact',contacts.size>0);
  $('clock').textContent=`${(f.t/1000).toFixed(3)} / ${(run.frames.at(-1).t/1000).toFixed(3)} s`;$('timeline').value=frameIndex;
  $('timeline').setAttribute('aria-valuetext',`${(f.t/1000).toFixed(3)} seconds`);
  $('poseHud').textContent=`X ${fmt(f.x)}   Y ${fmt(f.y+run.settings.routeOffsetY)} in   ·   ${fmt(f.heading)}°`;
  const motion=run.motions.find(m=>f.t>=m.start&&f.t<=m.end);$('activeCommand').textContent=motion?`${motion.kind} · line ${motion.line} · ${f.t<motion.end?'RUNNING':motion.exit}`:`line ${f.line} · ${f.liftState}`;
  if(currentLine!==f.line){document.querySelector('#code .active')?.classList.remove('active');const lineEl=$(`line-${f.line}`);lineEl?.classList.add('active');if(workspace==='playback'&&!$('source').hidden&&$('codeDetails').open)lineEl?.scrollIntoView({block:'nearest'});currentLine=f.line;}
  const eventIndex=run.events.findLastIndex(e=>e.t<=f.t);
  if(currentEvent!==eventIndex){document.querySelector('#events .current')?.classList.remove('current');$(`event-${eventIndex}`)?.classList.add('current');currentEvent=eventIndex;}
  $('previousFrame').disabled=frameIndex===0;$('nextFrame').disabled=frameIndex===run.frames.length-1;
  const commandTimes=run.events.filter(e=>['motion-start','lift-start','delay','claw'].includes(e.type));
  $('previousCommand').disabled=!commandTimes.some(e=>e.t<f.t);$('nextCommand').disabled=!commandTimes.some(e=>e.t>f.t);
  $('nextRelease').disabled=!run.events.some(e=>e.type==='release'&&e.t>f.t);
  updateInspect(f);updateMetrics();localVisibility();
  if(!recording.busy)$('recordCurrent').disabled=frameIndex===run.frames.length-1;
}
function indexAt(t){let lo=0,hi=run.frames.length-1;while(lo<hi){const mid=Math.ceil((lo+hi)/2);if(run.frames[mid].t<=t)lo=mid;else hi=mid-1;}return lo;}
function seek(t){pause();showFrame(indexAt(t));}
function pause(){playing=false;$('play').textContent='Play';}
function updateMetrics(){
  const m=metrics[frameIndex];if(!m)return;
  const value=(n,unit)=>Number.isFinite(n)?fmt(n,unit):'—';
  $('metricsTime').textContent=`${(run.frames[frameIndex].t/1000).toFixed(3)} s`;
  $('speedNow').textContent=value(m.speed,' in/s');$('angularNow').textContent=value(m.angular,' °/s');$('accelNow').textContent=value(m.acceleration,' in/s²');
  if(workspace==='metrics')charts?.draw(run.frames[frameIndex].t);
}
function localVisibility(){
  const local=$('localView').checked,p=objects.get(selection)?.position??robot.position;
  for(const[id,o]of objects)o.visible=o.userData.present!==false&&(!local||id==='robot'||id===selection||Math.hypot(o.position.x-p.x,o.position.y-p.y)<18);
  stage.traverse(o=>{if(o.userData.wall)o.visible=!local;if(o.isSprite)o.visible=!local||Math.hypot(o.position.x-p.x,o.position.y-p.y)<18;});
  path.visible=$('trail').checked&&!local;
}
function fit(mode='iso'){
  const p=selection==='robot'?robot.position.clone():objects.get(selection)?.position.clone()??new THREE.Vector3();
  $('localView').checked=mode==='side';localVisibility();
  if(mode==='side'){p.z=10;controls.target.copy(p);camera.position.copy(p).add(new THREE.Vector3(0,-55,3));}
  else if(mode==='top'){controls.target.set(0,0,0);camera.position.set(0,-.01,230);}
  else {controls.target.set(0,0,0);camera.position.set(145,-180,175);}
  controls.update();
  // Fit the field at narrow aspect ratios too; never change a user's camera
  // just because they switch workspaces or resize an already focused view.
  if(mode!=='side'){
    camera.aspect=viewport.clientWidth/Math.max(1,viewport.clientHeight);camera.updateProjectionMatrix();
    const half=run.field.dimensions.inside/2+12;
    for(let attempt=0;attempt<4;attempt++){
      camera.updateMatrixWorld();let extent=0;
      for(const x of [-half,half])for(const y of [-half,half])for(const z of [0,18]){
        const p=new THREE.Vector3(x,y,z).project(camera);extent=Math.max(extent,Math.abs(p.x),Math.abs(p.y));
      }
      if(extent<=.92)break;
      camera.position.sub(controls.target).multiplyScalar(extent/.9).add(controls.target);controls.update();
    }
  }
}
function focus(){const p=objects.get(selection)?.position.clone()??robot.position.clone();p.z=selection==='robot'?9:5;const dir=camera.position.clone().sub(controls.target).normalize();controls.target.copy(p);camera.position.copy(p).addScaledVector(dir,selection==='robot'?60:38);controls.update();}
async function load(runData){
  pause();
  // Prepare everything before replacing the previous playback. No run records are changed.
  const nextModel=await createRobotModel(),nextPreview=await RobotCollisionPreview.create(runData.field,nextModel.model);
  collisionPreview?.dispose();collisionPreview=nextPreview;robotModel=nextModel;contacts=new Set();
  run=runData;pause();frameIndex=0;time=0;currentLine=0;currentEvent=-1;
  realPlayback.setRun(run);
  metrics=deriveMetrics(run.frames);charts=createCharts(run.frames,metrics,seek);$('peakSpeed').textContent=fmt(finitePeak(metrics,'speed'),' in/s');
  buildScene();$('timeline').max=run.frames.length-1;$('duration').textContent=`${(run.frames.at(-1).t/1000).toFixed(2)} s`;
  $('timeLimit').textContent=`${run.settings.preset==='skills'?60:15} s nominal period · 5 ms recorded physics frames`;
  const modelCodes=new Set(['MODEL','TIMING','GRIP_HEIGHT','FIELD','MATCHLOADS','ASSISTED_INTERACTIONS','DOCKING_MODEL']);
  const modelNotes=run.warnings.filter(e=>modelCodes.has(e.code)),checks=run.warnings.filter(e=>!modelCodes.has(e.code)).sort((a,b)=>a.t-b.t);
  $('warningCount').textContent=checks.length;$('modelNotesTitle').textContent=`Model assumptions (${modelNotes.length})`;$('sourceName').textContent=run.sourceName;
  $('code').innerHTML=run.source.split('\n').map((s,i)=>`<span class="line" id="line-${i+1}"><span class="ln">${i+1}</span>${escape(s)}</span>`).join('');
  $('events').innerHTML=run.events.map((e,i)=>`<button class="event" id="event-${i}" data-time="${e.t}" data-state="${escape(e.state)}"><span class="stamp">${(e.t/1000).toFixed(3)} s · line ${e.line}</span>${escape(e.text)} ${escape(e.state)}</button>`).join('');
  const warningRows=rows=>rows.map(e=>`<button class="warning" data-time="${e.t}"><span class="stamp">${(e.t/1000).toFixed(3)} s · ${escape(e.code)}${e.line?' · line '+e.line:''}</span>${escape(e.text)}</button>`).join('');
  $('warningsList').innerHTML=warningRows(checks)||'<p>No timed warnings recorded. This does not certify physical clearance or scoring.</p>';$('modelNotes').innerHTML=warningRows(modelNotes);
  for(const id of ['events','warningsList','modelNotes'])$(id).querySelectorAll('[data-time]').forEach(el=>el.onclick=()=>seek(+el.dataset.time));
  document.querySelectorAll('#code .line').forEach(el=>el.onclick=()=>{const line=+el.id.slice(5);const e=run.events.find(e=>e.line===line);if(e)seek(e.t);});
  $('buildStatus').textContent=`${run.complete?'Route executed':'Partial run — inspect error'} · ${run.motions.length} motions · source ${run.sourceSha256.slice(0,8)}`;
  $('buildStatus').classList.toggle('error',!run.complete);$('routine').value=run.routine;$('preset').value=run.settings.preset;
  $('fieldBasis').textContent=`field ${run.field.rotationDeg??0}° CCW · VEX dimensions`;
  restoreSettings();
  dl('modelDetails', [['Drive type','Tank / differential'],['Robot CAD',robotModel.model.sourceName],['Origin from CAD','1 in away from aligner'],['Collision response',run.settings.robotCollisions==='fixed'?'Fixed field · recorded contacts':'Off · overlap preview'],['Collision coverage','302 drivetrain + detailed aligner shapes'],['Track width',fmt(run.config.trackWidthIn,' in')],['Wheel diameter',fmt(run.config.wheelDiameterIn,' in')],['Nominal wheel speed',`${run.config.wheelRpm} RPM`],['Carriage bottom',fmt(run.config.bottomHeightIn,' in')],['Rear grip offset','9 in behind center'],['Field inside span',fmt(run.field.dimensions.inside,' in')],['Field rotation',`${run.field.rotationDeg??0}° CCW; robot coordinates unchanged`],['Field geometry','VEX Appendix A drawing reconstruction'],['Gravity','9.81 m/s²'],['Physics timestep',run.settings.robotCollisions==='fixed'?'≤5 ms · adaptive substeps':'5 ms']]);
  showFrame(0);
  updateRecordingPlan();recording.notify();
}
function readSettings(){
  const settings={...run.settings,robotCollisions:$('robotCollisions').value,matchloaderDock:$('matchloaderDock').checked,dockX:Number($('dockX').value),dockY:Number($('dockY').value),preset:$('preset').value,interactionMode:$('interactionMode').value,scoreRadius:Number($('scoreRadius').value),
    firstGoalId:$('firstGoalId').value,firstGoalStartingPins:Number($('firstGoalStartingPins').value)};
  for(const key of Object.keys(settings)){const e=$(key);if(!e)continue;settings[key]=e.type==='checkbox'?e.checked:e.type==='number'?Number(e.value):e.value;}
  settings.fieldRotationDeg=Number($('fieldRotationDeg').value);settings.perimeter=$('perimeter').value;
  return settings;
}
function dirtyState(){
  if(!run)return;const settings=readSettings(),dirty=$('routine').value!==run.routine||Object.keys(settings).some(k=>settings[k]!==
    (k==='robotCollisions'?(run.settings[k]??'off'):run.settings[k]));
  $('pending').hidden=!dirty;$('configStatus').textContent=dirty?'Unapplied edits · current playback is unchanged.':'Settings match this playback.';$('discardSettings').disabled=!dirty;
}
function syncRotationToggle(){
  Object.assign($('rotateField90'),rotationToggleState(Number($('fieldRotationDeg').value)));
}
function setFieldDefault(preset){
  $('preset').value=preset;
  $('fieldRotationDeg').value=defaultFieldRotation(preset);
  syncRotationToggle();
}
function restoreSettings(){
  $('robotCollisions').value=run.settings.robotCollisions??'off';
  $('interactionMode').value=run.settings.interactionMode??'physics';
  $('scoreRadius').value=run.settings.scoreRadius??6;
  $('firstGoalId').value=run.settings.firstGoalId??'R-W';
  $('fieldRotationDeg').value=run.settings.fieldRotationDeg??0;
  $('perimeter').value=run.settings.perimeter??'metal';
  $('firstGoalStartingPins').value=run.settings.firstGoalStartingPins??0;
  $('matchloaderDock').checked=run.settings.matchloaderDock??false;
  $('dockX').value=run.settings.dockX??58.8;$('dockY').value=run.settings.dockY??-11.3;
  for(const [key,value]of Object.entries(run.settings)){if($(key)){$(key).type==='checkbox'?$(key).checked=value:$(key).value=value;}}
  $('routine').value=run.routine;syncCollisionControl();syncRotationToggle();dirtyState();
}
function syncCollisionControl(){
  const fixed=$('robotCollisions').value==='fixed';$('matchloaderDock').disabled=fixed;
  if(fixed)$('matchloaderDock').checked=false;
}
async function rebuild(){
  if(recording.busy)return;
  if(!$('configForm').checkValidity()){switchWorkspace('configuration');$('configForm').reportValidity();return;}
  pause();$('simulate').disabled=$('apply').disabled=true;$('loading').hidden=false;$('buildStatus').textContent='Compiling host route / generating physics…';
  const settings=readSettings();
  try{const result=await fetch('/api/simulate',{method:'POST',headers:{'Content-Type':'application/json','X-Sim-Token':token},body:JSON.stringify({routine:$('routine').value,settings})});const data=await result.json();if(data.error)throw Error(data.error);await load(data.run);}
  catch(error){$('buildStatus').textContent='Build failed — previous playback retained';$('buildStatus').classList.add('error');alert(error.message);}
  finally{$('simulate').disabled=$('apply').disabled=false;$('loading').hidden=true;dirtyState();}
}
$('simulate').onclick=rebuild;$('configForm').onsubmit=e=>{e.preventDefault();rebuild();};$('configForm').oninput=dirtyState;$('discardSettings').onclick=restoreSettings;
$('robotCollisions').onchange=()=>{syncCollisionControl();dirtyState();};
$('rotateField90').onchange=()=>{$('fieldRotationDeg').value=$('rotateField90').checked?90:0;syncRotationToggle();dirtyState();};
$('fieldRotationDeg').onchange=()=>{syncRotationToggle();dirtyState();};
$('preset').onchange=()=>{setFieldDefault($('preset').value);dirtyState();};
$('routine').onchange=()=>{
  const routine=$('routine').value,preset=routineFieldPreset(routine);if(preset)setFieldDefault(preset);
  for(const [key,value]of Object.entries(routineFrameSettings(routine))){const el=$(key);el.type==='checkbox'?el.checked=value:el.value=value;}
  dirtyState();
};
$('selection').onchange=()=>{selection=$('selection').value;updateInspect(run.frames[frameIndex]);localVisibility();};$('focus').onclick=$('inspectFocus').onclick=focus;$('fit').onclick=()=>fit();
document.querySelectorAll('[data-view]').forEach(b=>b.onclick=()=>fit(b.dataset.view));
function setTabs(attribute,id){
  document.querySelectorAll(`[${attribute}]`).forEach(b=>{const selected=b.getAttribute(attribute)===id;b.setAttribute('aria-selected',selected);b.tabIndex=selected?0:-1;$(b.getAttribute(attribute)).hidden=!selected;});
}
function switchWorkspace(id){
  if(id!=='recording'&&recording.busy)recording.stop('Left recording tab — partial clip');
  if(id==='real')pause();else realPlayback.pause();
  document.querySelector('footer').hidden=id==='real';
  workspace=id;setTabs('data-workspace',id);
  if(id==='playback'||id==='recording'){$(id).prepend(viewport);resizeViewport();}
  if(id==='metrics')updateMetrics();
}
document.querySelectorAll('[data-tab]').forEach(b=>b.onclick=()=>setTabs('data-tab',b.dataset.tab));
document.querySelectorAll('[data-workspace]').forEach(b=>b.onclick=()=>switchWorkspace(b.dataset.workspace));
$('codeDetails').ontoggle=()=>{if($('codeDetails').open)$(`line-${currentLine}`)?.scrollIntoView({block:'nearest'});};
$('metricsShortcut').onclick=()=>{switchWorkspace('metrics');$('tab-metrics').focus();};
document.querySelectorAll('[role=tablist]').forEach(list=>list.addEventListener('keydown',e=>{
  const tabs=[...list.querySelectorAll('[role=tab]')],i=tabs.indexOf(document.activeElement);if(i<0)return;
  let next;if(e.key==='ArrowRight')next=(i+1)%tabs.length;else if(e.key==='ArrowLeft')next=(i-1+tabs.length)%tabs.length;else if(e.key==='Home')next=0;else if(e.key==='End')next=tabs.length-1;else return;
  e.preventDefault();e.stopPropagation();tabs[next].click();tabs[next].focus();
}));
$('trail').onchange=localVisibility;$('localView').onchange=localVisibility;$('timeline').oninput=()=>{pause();showFrame(+$('timeline').value);};
$('collisionWireframe').onchange=()=>robotModel?.showContacts(contacts,$('collisionWireframe').checked,run?.settings.robotCollisions==='fixed'?collisionPreview.nonblockingContacts:new Set());
function download(name,value){const url=URL.createObjectURL(new Blob([JSON.stringify(value,null,2)],{type:'application/json'}));const a=document.createElement('a');a.href=url;a.download=name;a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);}
$('exportRun').onclick=()=>download(`${run.routine}-playback.json`,run);
$('exportInventory').onclick=()=>download('field-inventory.json',{preset:run.settings.preset,units:'inches',coordinates:'field center X right Y north Z up',...run.field});
$('play').onclick=()=>{if(frameIndex===run.frames.length-1)showFrame(0);playing=!playing;$('play').textContent=playing?'Pause':'Play';};
$('previousFrame').onclick=()=>{pause();showFrame(frameIndex-1);};$('nextFrame').onclick=()=>{pause();showFrame(frameIndex+1);};
const jump=direction=>{const points=run.events.filter(e=>['motion-start','lift-start','delay','claw'].includes(e.type));const e=direction>0?points.find(e=>e.t>time):points.findLast(e=>e.t<time);if(e)seek(e.t);};
$('previousCommand').onclick=()=>jump(-1);$('nextCommand').onclick=()=>jump(1);$('nextRelease').onclick=()=>{const e=run.events.find(e=>e.type==='release'&&e.t>time);if(e)seek(e.t);};
window.addEventListener('keydown',e=>{if(!run||['INPUT','SELECT','TEXTAREA','BUTTON','SUMMARY','VIDEO'].includes(e.target.tagName)||!$('loading').hidden)return;if(workspace==='real'){realPlayback.keyboard(e);return;}if(e.key.toLowerCase()==='f'&&['playback','recording'].includes(workspace))fit();if(e.code==='Space'){e.preventDefault();$('play').click();}if(e.key==='ArrowRight'){e.preventDefault();$('nextFrame').click();}if(e.key==='ArrowLeft'){e.preventDefault();$('previousFrame').click();}});
const raycaster=new THREE.Raycaster();let press;
renderer.domElement.addEventListener('pointerdown',e=>{if(e.button===0)press=[e.clientX,e.clientY];});
renderer.domElement.addEventListener('pointerup',e=>{if(e.button!==0||!press||Math.hypot(e.clientX-press[0],e.clientY-press[1])>4)return;const r=renderer.domElement.getBoundingClientRect();raycaster.setFromCamera(new THREE.Vector2((e.clientX-r.left)/r.width*2-1,-(e.clientY-r.top)/r.height*2+1),camera);const hit=raycaster.intersectObjects(pickables,false)[0];if(hit){selection=hit.object.userData.id;$('selection').value=selection;updateInspect(run.frames[frameIndex]);}press=null;});
function resizeViewport(){const w=viewport.clientWidth,h=viewport.clientHeight;if(!w||!h)return;renderer.setSize(w,h);camera.aspect=w/h;camera.updateProjectionMatrix();}
new ResizeObserver(resizeViewport).observe(viewport);
new ResizeObserver(()=>{document.querySelector('.modelBadge').style.top=`${document.querySelector('.viewbar').offsetHeight+24}px`;}).observe(document.querySelector('.viewbar'));
new ResizeObserver(()=>{if(run&&workspace==='metrics')updateMetrics();}).observe($('metrics'));
function animate(timestamp){
  requestAnimationFrame(animate);let reachedEnd=false;
  if(playing&&run){const next=time+Math.min(100,timestamp-last)*+$('speed').value;const i=indexAt(next);showFrame(i);time=next;if(i>=run.frames.length-1){pause();reachedEnd=true;}}
  last=timestamp;
  // Leave GPU time to the real video while the 3D viewport is hidden.
  if(workspace==='playback'||workspace==='recording'){controls.update();renderer.render(scene,camera);}
  if(recording.state==='recording'){
    copyVideoFrame();$('recordElapsed').textContent=`${(recording.snapshot().elapsedMs/1000).toFixed(1)} s`;
    // Let captureStream encode the final rendered pose before stopping.
    if(reachedEnd)recordEndTimer=setTimeout(()=>recording.stop('Reached route end'),150);
  }
}
requestAnimationFrame(animate);
try{const data=await initialState;token=data.token;$('routine').innerHTML=data.routines.map(r=>`<option value="${escape(r)}">${escape(routineLabel(r))}</option>`).join('');await load(data.run);fit();}
catch(error){$('buildStatus').textContent=error.message;$('buildStatus').classList.add('error');}
// Read-only probe for browser smoke tests; no path to robot or simulator commands.
window.simulatorDebug=()=>({frame:frameIndex,time,playing,workspace,camera:camera.position.toArray(),target:controls.target.toArray(),objects:objects.size,complete:run?.complete,routine:run?.routine,settings:run?.settings,metric:metrics[frameIndex],charts:document.querySelectorAll('.chartCard canvas').length});
}
