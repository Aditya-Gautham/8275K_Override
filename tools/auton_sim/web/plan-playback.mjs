import {selectWorkspace, setPlaying, showPanel} from './studio.mjs';
import {routeData,tapeLines} from './route-data.mjs';
import {playbackTelemetry, contactLabel, motionCue} from './telemetry.mjs';
import {mechanismPlayback, rig, jawPath, jawPoint, toggleMount, togglePath, togglePitch} from './mechanism-pose.mjs';
// Browser compatibility view only: replay existing frames, never re-simulate physics.
// Canvas 2D needs no WebGL. Robot/piece symbols are NOT collision geometry.
import {deriveMetrics,finitePeak} from './metrics.mjs';
import {createCharts} from './charts.mjs';
import {playbackIssues} from './warnings.mjs';
import {defaultFieldRotation,defaultStartingPins,routineFieldPreset,rotationToggleState,routineFrameSettings} from './field-settings.mjs';
import {prepareControls,showPlaybackControls,restoreForm,readForm,rebuildPlayback,watchSavedSource} from './auton-session.mjs';

export function frameAt(frames,time){
  let lo=0,hi=frames.length-1;
  while(lo<hi){const mid=Math.ceil((lo+hi)/2);if(frames[mid].t<=time)lo=mid;else hi=mid-1;}
  return lo;
}
export function planPoint(x,y,width,height,span,center={x:0,y:0}){
  const scale=Math.max(1,Math.min(width-60,height-140))/span;
  return {x:width/2+(x-center.x)*scale,y:height/2+10-(y-center.y)*scale,scale};
}
export function noseVector(degrees){const a=degrees*Math.PI/180;return {x:Math.sin(a),y:Math.cos(a)};}

// Symbol only: the crossbar is a height gauge, not fore/aft carriage motion.
export function drawPlanRobot(ctx,point,frame,pose,liftRange){
  const scale=Math.max(1.7,point.scale),color=frame.contacts?.length?'#ff5353':'#96edfa';
  ctx.save();ctx.translate(point.x,point.y);ctx.rotate(frame.heading*Math.PI/180);ctx.scale(scale,-scale);
  ctx.lineCap=ctx.lineJoin='round';
  function stroke(points,ink,width){
    ctx.beginPath();
    points.forEach(([x,y],i)=>i?ctx.lineTo(x,y):ctx.moveTo(x,y));
    ctx.lineWidth=Math.max(1.25/scale,width);ctx.strokeStyle=ink;ctx.stroke();
  }
  ctx.fillStyle='#112a38';ctx.fillRect(-6,-5.7,12,10.5);
  ctx.lineWidth=.65;ctx.strokeStyle=color;ctx.strokeRect(-6,-5.7,12,10.5);
  ctx.fillStyle=color;ctx.beginPath();ctx.moveTo(0,4.1);ctx.lineTo(-2.3,1);
  ctx.lineTo(0,1.8);ctx.lineTo(2.3,1);ctx.closePath();ctx.fill();

  // Project the raised/deployed front linkage onto the field plane.
  const angle=togglePitch(pose.deployed),front=y=>toggleMount.hingeY+y*Math.cos(angle)-toggleMount.tieZ*Math.sin(angle);
  for(const side of [-1,1]){
    const x=side*rig.railX;
    stroke([[x,-4.7],[x,.4]],'#7495a5',.66);
    stroke([[side*toggleMount.x,toggleMount.footY],[side*toggleMount.x,toggleMount.hingeY],
      ...togglePath.map(([x,y])=>[side*x,front(y)])],'#dceafa',.76);
    stroke(jawPath.map(p=>jawPoint(side,pose.jawAngle,p)),'#ffb457',.88);
  }
  stroke([-1,1].map(s=>[s*togglePath[2][0],front(toggleMount.tieY)]),'#dceafa',.8);
  stroke([[-rig.jawPivotX,rig.jawPivotY],[rig.jawPivotX,rig.jawPivotY]],'#ffb457',.75);
  const carriage=-4.7+5.1*pose.lift/liftRange;
  stroke([[-rig.railX,carriage],[rig.railX,carriage]],'#fff',1);
  ctx.restore();
}

export async function startPlanPlayback({initialState,realPlayback,driver}){
  const $=id=>document.getElementById(id),esc=s=>String(s??'').replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
  const fmt=(n,u='')=>Number.isFinite(n)?n.toFixed(2)+u:'—';
  const viewport=$('viewport'),canvas=document.createElement('canvas'),ctx=canvas.getContext('2d');
  if(!ctx){$('buildStatus').classList.add('error');$('buildStatus').textContent='This browser cannot create a drawing canvas. Real Playback remains available.';return;}
  canvas.setAttribute('aria-label','2D simulated field, route, robot heading, lift, claw and toggles');viewport.appendChild(canvas);
  viewport.setAttribute('aria-label','2D field and simulated robot');
  document.querySelector('.modelBadge').textContent='2D compatibility view · WebGL unavailable · same simulation frames';
  $('legend').title='Arrow: nose · White: lift · Orange: claw · Silver: front toggles';
  $('cameraHelp').querySelector('p').textContent='2D view · The white bar shows lift relative to this run’s peak. Orange jaws grip at the rear. Silver arms deploy at the nose. Symbols are not clearance geometry.';
  for(const el of document.querySelectorAll('[data-view]')){
    el.disabled=el.dataset.view!=='top';el.setAttribute('aria-pressed',!el.disabled);
    el.onclick=()=>{zoom=false;draw();};
  }
  for(const id of ['localView','cameraFov','collisionWireframe','mechanismGuides','tab-recording']){$(id).disabled=true;$(id).title='Unavailable in the 2D compatibility view';}
  $('mechanismGuides').checked=false;
  $('mechanismNow').textContent='Mechanism guides require 3D. The 2D silhouette shows motion only.';
  document.querySelector('.fovControl').hidden=true;
  $('collisionNow').textContent='Loading recorded collision status…';
  $('collisionNote').textContent='Recorded CAD contacts are replayed here; the 2D silhouette gives no clearance verdict. Ignored overlap previews require the 3D view.';
  $('recordStatus').textContent='Recording requires the 3D renderer. Real video labeling is available in Real Playback.';
  $('selection').innerHTML='<option value="robot">Robot / odometry center</option>';
  $('selectionEvidence').textContent='The silhouette is not a measured footprint. Lift, claw and toggle animations use the same simulation frames as 3D playback.';
  let run,session,index=0,time=0,playing=false,last=0,zoom=false,busy=false,metrics=[],charts;
  let refreshSavedSource=()=>{};
  let workspace=document.querySelector('[data-workspace][aria-pressed=true]')?.dataset.workspace??'playback';
  const dl=(id,rows)=>{$(id).innerHTML=rows.map(([k,v])=>`<dt>${esc(k)}</dt><dd>${esc(v)}</dd>`).join('');};
  let route,telemetry,mechanism,liftRange;
  function pause(){playing=false;setPlaying(false);}
  function draw(){
    if(!run||workspace!=='playback')return;
    const w=viewport.clientWidth,h=viewport.clientHeight;if(!w||!h)return;
    const ratio=Math.min(devicePixelRatio,2);
    if(canvas.width!==Math.round(w*ratio)||canvas.height!==Math.round(h*ratio)){canvas.width=Math.round(w*ratio);canvas.height=Math.round(h*ratio);}
    ctx.setTransform(ratio,0,0,ratio,0,0);ctx.fillStyle='#151e28';ctx.fillRect(0,0,w,h);
    const f=run.frames[index],offset=run.settings.routeOffsetY??0,half=run.field.dimensions.inside/2;
    const center=zoom?{x:f.x,y:f.y+offset}:{x:0,y:0},span=zoom?48:half*2+12;
    const p=(x,y)=>planPoint(x,y,w,h,span,center),scale=p(0,0).scale;
    function line(points,color,width=1){ctx.strokeStyle=color;ctx.lineWidth=width;ctx.beginPath();points.forEach(([x,y],i)=>{const q=p(x,y);i?ctx.lineTo(q.x,q.y):ctx.moveTo(q.x,q.y);});ctx.stroke();}
    const tl=p(-half,half);ctx.fillStyle='#34404a';ctx.fillRect(tl.x,tl.y,half*2*scale,half*2*scale);
    for(let n=-72;n<=72;n+=24){line([[Math.max(-half,n),-half],[Math.max(-half,n),half]],'#4a5660');line([[-half,Math.max(-half,n)],[half,Math.max(-half,n)]],'#4a5660');}
    line([[-half,-half],[-half,half],[half,half],[half,-half],[-half,-half]],'#c2cbd1',2);
    line([[-half,0],[half,0]],'#697985');line([[0,-half],[0,half]],'#697985');
    for(const seg of tapeLines(run.field))line([[seg.x,seg.y],[seg.u,seg.v]],seg.color,seg.width*scale);
    ctx.font='11px system-ui';ctx.fillStyle='#b6c9d7';ctx.textAlign='center';ctx.fillText('+Y / 0°',w/2,Math.max(100,tl.y-9));
    const color=v=>({red:'#ed7777',blue:'#6bafff',yellow:'#f3cf75',neutral:'#c2cbd1'}[v]??'#c2cbd1');
    for(const g of run.field.goals){const q=p(g.x,g.y),s=run.field.dimensions.goalBase*scale;ctx.strokeStyle=color(g.color);ctx.lineWidth=2;ctx.strokeRect(q.x-s/2,q.y-s/2,s,s);ctx.fillStyle=color(g.color);ctx.fillText(g.id,q.x,q.y-s/2-4);}
    for(const l of run.field.loaders){const q=p(l.x,l.y);ctx.fillStyle=color(l.color);ctx.fillRect(q.x-4,q.y-4,8,8);}
    for(const t of run.field.toggles??[]){const v=noseVector(t.heading??0),d=run.field.dimensions.toggleLength/2;line([[t.x-v.x*d,t.y-v.y*d],[t.x+v.x*d,t.y+v.y*d]],'#bbc4ce',3);}
    for(let k=0;k<run.objectIds.length;k++){const xyz=run.objectStates[index]?.[k];if(!xyz)continue;const q=p(xyz[0],xyz[1]),o=run.field.objects.find(o=>o.id===run.objectIds[k]);ctx.fillStyle=color(o?.color);ctx.beginPath();ctx.arc(q.x,q.y,Math.max(2,1.5*scale),0,2*Math.PI);ctx.fill();}
    if($('trail').checked) {
      ctx.lineCap='round';ctx.lineJoin='round';
      line(route.points,'#0a3741',5);line(route.points,'#26c3ca',2.8);
      line(route.points.slice(0,route.ends[index]+1),'#c6ff56',3);
    }
    drawPlanRobot(ctx,p(f.x,f.y+offset),f,mechanism(index),liftRange);
  }
  function updateMetrics(){
    if(!run)return;const m=metrics[index];$('metricsTime').textContent=fmt(time/1000,' s');
    $('speedNow').textContent=fmt(m?.speed,' in/s');$('angularNow').textContent=fmt(m?.angular,' °/s');$('accelNow').textContent=fmt(m?.acceleration,' in/s²');
    if(workspace==='metrics')charts.draw(run.frames[index].t);
  }
  function show(i){
    if(!run)return;index=Math.max(0,Math.min(run.frames.length-1,i));const f=run.frames[index];time=f.t;
    telemetry(index);
    $('poseHud').textContent=`X ${fmt(f.x)} · Y ${fmt(f.y+(run.settings.routeOffsetY??0))} in · ${fmt(f.heading)}°`;
    $('heightNow').textContent=fmt(f.height,' in');$('heightTarget').textContent=`Target ${fmt(f.targetHeight,' in')}`;
    $('clawNow').textContent=f.clawClosed?'Closed':'Open';$('heldNow').textContent=f.heldIds?.length?`Holding ${f.heldIds.length} objects`:'No object held';
    $('collisionNow').textContent=run.settings.robotCollisions==='fixed'?
      (f.contacts?.length?`Recorded blocking contact: ${[...new Set(f.contacts.map(c=>contactLabel(c.obstacleId)))].join(', ')}`:'Fixed-field response on · no recorded contact at this frame'):
      'Collision response off · legacy recording / comparison';
    $('collisionNow').classList.toggle('contact',!!f.contacts?.length);
    dl('robotNow',[['Field position',`${fmt(f.x)}, ${fmt(f.y+(run.settings.routeOffsetY??0))} in`],['Nose heading',fmt(f.heading,'°')],['Lift state',f.liftState],['View','2D · same simulated frames']]);
    dl('selectionValues',[['Left / right output',`${fmt(f.left)} / ${fmt(f.right)}`]]);
    dl('mechanismValues',[['Carriage height',fmt(f.height,' in')],['Lift command',fmt(f.liftMv/1000,' V')],['Claw command',f.clawClosed?'Closed':'Open'],['Toggle command',f.togglesDown?'Down':'Up']]);
    const motion=run.motions.find(m=>time>=m.start&&time<=m.end);$('activeCommand').textContent=motion?motionCue(motion,time):`line ${f.line} · ${f.liftState}`;
    document.querySelector('#code .active')?.classList.remove('active');$(`line-${f.line}`)?.classList.add('active');
    $('previousFrame').disabled=index===0;$('nextFrame').disabled=index===run.frames.length-1;updateMetrics();draw();
  }
  function seek(t){pause();show(frameAt(run.frames,t));}
  function switchWorkspace(id){
    pause();if(id!=='real')realPlayback.pause();
    if(id!=='driver')driver.leave();
    workspace=id;selectWorkspace(id);
    if(id==='driver')driver.enter(run);
    draw();updateMetrics();
  }
  document.querySelectorAll('[data-workspace]').forEach(b=>b.onclick=()=>switchWorkspace(b.dataset.workspace));
  $('fit').onclick=()=>{zoom=false;draw();};$('focus').onclick=$('inspectFocus').onclick=()=>{zoom=true;draw();};$('trail').onchange=draw;
  $('play').onclick=()=>{if(!run)return;if(index===run.frames.length-1)show(0);playing=!playing;last=performance.now();setPlaying(playing);};
  $('previousFrame').onclick=()=>{pause();show(index-1);};$('nextFrame').onclick=()=>{pause();show(index+1);};
  const jump=dir=>{if(!run)return;const events=run.events.filter(e=>['motion-start','lift-start','delay','claw'].includes(e.type));const e=dir>0?events.find(e=>e.t>time):events.findLast(e=>e.t<time);if(e)seek(e.t);};
  $('previousCommand').onclick=()=>jump(-1);$('nextCommand').onclick=()=>jump(1);$('nextRelease').onclick=()=>{const e=run?.events.find(e=>e.type==='release'&&e.t>time);if(e)seek(e.t);};
  $('metricsShortcut').onclick=()=>switchWorkspace('metrics');
  window.addEventListener('keydown',e=>{if(workspace==='driver'||!run||busy||['INPUT','SELECT','TEXTAREA','BUTTON','SUMMARY','VIDEO'].includes(e.target.tagName))return;if(workspace==='real'){realPlayback.keyboard(e);return;}if(workspace==='configuration')return;if(e.code==='Space'){e.preventDefault();$('play').click();}if(e.key==='ArrowRight'){e.preventDefault();$('nextFrame').click();}if(e.key==='ArrowLeft'){e.preventDefault();$('previousFrame').click();}if(e.key.toLowerCase()==='f')$('fit').click();});
  document.addEventListener('visibilitychange',()=>{if(document.hidden)pause();});
  function restore(){
    if(!session)return;
    restoreForm(run??session);syncCollisionControl();
    $('configStatus').textContent=run?'Settings match this playback.':'Settings for the first simulation.';
  }
  function load(next){
    if(!next.frames?.length)throw Error('Simulator returned no frames.');
    showPlaybackControls({recording:false});
    run=next;pause();metrics=deriveMetrics(run.frames);charts=createCharts(run.frames,metrics,seek);realPlayback.setRun(run);
    $('tab-driver').disabled=false;
    $('timeLimit').textContent=run.preview?'Quick preview · no contact or scoring':'2D compatibility · recorded simulation timestamps';
    $('sourceName').textContent=run.sourceName;$('code').innerHTML=run.source.split('\n').map((s,i)=>`<span class="line" id="line-${i+1}"><span class="ln">${i+1}</span>${esc(s)}</span>`).join('');
    $('events').innerHTML=run.events.filter(e=>e.type!=='collision').map(e=>`<button class="event" data-time="${e.t}"><span class="stamp">${(e.t/1000).toFixed(3)} s · line ${e.line}</span>${esc(e.text)} ${esc(e.state)}</button>`).join('');
    route=routeData(run.frames,run.settings.routeOffsetY);telemetry=playbackTelemetry(run,metrics,seek);
    mechanism=mechanismPlayback(run);
    liftRange=run.frames.reduce((peak,f)=>Math.max(peak,f.height-run.config.bottomHeightIn),1);
    const checks=playbackIssues(run);
    $('warningCount').textContent=checks.length;$('warningsList').innerHTML=checks.map(e=>`<button class="warning" data-time="${e.t}"><span class="stamp">${(e.t/1000).toFixed(3)} s · ${esc(e.code)}${e.line?' · line '+e.line:''}</span>${esc(e.text)}</button>`).join('')||'<p>No timeouts or faults recorded.</p>';
    for(const el of document.querySelectorAll('[data-time]'))el.onclick=()=>seek(+el.dataset.time);
    for(const el of document.querySelectorAll('#code .line'))el.onclick=()=>{const e=run.events.find(e=>e.line===+el.id.slice(5));if(e)seek(e.t);};
    $('peakSpeed').textContent=fmt(finitePeak(metrics,'speed'),' in/s');
    dl('modelDetails',[['View','2D compatibility; recorded CAD contacts'],['Motion data','Same saved simulation frames'],['Field inside',fmt(run.field.dimensions.inside,' in')],['Field rotation',fmt(run.field.rotationDeg,'°')]]);
    $('buildStatus').textContent=`${run.complete?'Route executed':'Partial run'} · ${run.motions.length} motions · 2D (WebGL unavailable)`;
    $('simulate').disabled=false;
    $('buildStatus').classList.toggle('error',!run.complete);
    restore();show(0);
    if(!run.complete||(!run.motions.length&&checks.some(e=>e.code==='SOURCE')))showPanel('warnings');
  }
  const dirty=()=>{$('pending').hidden=false;$('configStatus').textContent='Unapplied edits · current playback is unchanged.';};
  function syncCollisionControl(){const fixed=$('robotCollisions').value==='fixed';$('matchloaderDock').disabled=fixed;$('fitStart').disabled=!fixed;if(fixed)$('matchloaderDock').checked=false;}
  $('robotCollisions').onchange=()=>{syncCollisionControl();dirty();};
  $('configForm').oninput=dirty;$('discardSettings').onclick=restore;
  $('rotateField90').onchange=()=>{$('fieldRotationDeg').value=$('rotateField90').checked?90:0;dirty();};
  $('fieldRotationDeg').onchange=()=>{Object.assign($('rotateField90'),rotationToggleState(+$('fieldRotationDeg').value));dirty();};
  const preset=(changed=true)=>{
    $('fieldRotationDeg').value=defaultFieldRotation($('preset').value);
    if(changed)$('firstGoalStartingPins').value=defaultStartingPins($('preset').value);
    Object.assign($('rotateField90'),rotationToggleState(+$('fieldRotationDeg').value));dirty();
  };
  $('preset').onchange=()=>preset();$('routine').onchange=()=>{
    const routine=$('routine').value,p=routineFieldPreset(routine);
    if(p){const changed=p!==$('preset').value;$('preset').value=p;preset(changed);}
    for(const [key,value]of Object.entries(routineFrameSettings(routine))){const el=$(key);el.type==='checkbox'?el.checked=value:el.value=value;}
    dirty();
  };
  async function rebuild(preview=false){
    if(busy||!session)return;
    if(!$('configForm').checkValidity()){switchWorkspace('configuration');$('configForm').reportValidity();return;}
    busy=true;pause();$('simulate').disabled=$('apply').disabled=$('quickPreview').disabled=true;$('loading').hidden=false;
    $('buildStatus').classList.remove('error');$('buildStatus').textContent='Simulating…';
    try{
      await rebuildPlayback(session,$('routine').value,readForm(run??session),preview,next=>{
        if(!run)switchWorkspace('playback');
        load(next);
      });
    }catch(e){
      $('buildStatus').classList.add('error');
      $('buildStatus').textContent=(run?'Previous playback retained. ':'')+e.message;
    }finally{busy=false;$('simulate').disabled=$('apply').disabled=$('quickPreview').disabled=false;$('loading').hidden=true;refreshSavedSource();}
  }
  $('simulate').onclick=()=>rebuild();$('quickPreview').onclick=()=>rebuild(true);$('configForm').onsubmit=e=>{e.preventDefault();rebuild();};
  function download(name,data){const url=URL.createObjectURL(new Blob([JSON.stringify(data)],{type:'application/json'})),a=document.createElement('a');a.href=url;a.download=name;a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);}
  $('exportRun').onclick=()=>download(`${run.routine}-playback.json`,run);$('exportInventory').onclick=()=>download('field-inventory.json',run.field);
  new ResizeObserver(()=>{draw();updateMetrics();}).observe(viewport);new ResizeObserver(updateMetrics).observe($('metrics'));
  function animate(now){
    if(playing&&run){const next=Math.min(run.frames.at(-1).t,time+Math.min(100,now-last)*+$('speed').value);show(frameAt(run.frames,next));time=next;if(index===run.frames.length-1)pause();}
    last=now;requestAnimationFrame(animate);
  }
  try{
    session=await initialState;
    prepareControls(session);
    if(session.run)load(session.run);
    else restore();
    refreshSavedSource=watchSavedSource(session,()=>run);
    requestAnimationFrame(animate);
  }
  catch(e){$('buildStatus').textContent=`Playback failed: ${e.message}`;$('buildStatus').classList.add('error');}
}
