// Browser compatibility view only: replay existing frames, never re-simulate physics.
// Canvas 2D needs no WebGL. Robot/piece symbols are NOT collision geometry.
import {deriveMetrics,finitePeak} from './metrics.mjs';
import {createCharts} from './charts.mjs';
import {timeoutWarnings} from './warnings.mjs';
import {defaultFieldRotation,routineFieldPreset,rotationToggleState,routineFrameSettings,routineLabel} from './field-settings.mjs';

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

export async function startPlanPlayback({initialState,realPlayback}){
  const $=id=>document.getElementById(id),esc=s=>String(s??'').replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
  const fmt=(n,u='')=>Number.isFinite(n)?n.toFixed(2)+u:'—';
  const viewport=$('viewport'),canvas=document.createElement('canvas'),ctx=canvas.getContext('2d');
  if(!ctx){$('buildStatus').textContent='This browser cannot create a drawing canvas. Real Playback remains available.';return;}
  canvas.setAttribute('aria-label','2D simulated field, route and robot heading');viewport.appendChild(canvas);
  viewport.setAttribute('aria-label','2D field and simulated robot');
  document.querySelector('.modelBadge').textContent='2D compatibility view · WebGL unavailable · same simulation frames';
  $('legend').textContent='Cyan = simulated path · arrow = robot nose · orange = rear grip · symbols not clearance geometry';
  $('cameraHelp').querySelector('p').textContent='Top-down view. Space: play/pause · ← / →: one recorded frame · F: fit field. Use Real Playback to label your robot video.';
  for(const el of document.querySelectorAll('[data-view]')){el.disabled=el.dataset.view!=='top';el.onclick=()=>{zoom=false;draw();};}
  for(const id of ['localView','cameraFov','collisionWireframe','tab-recording']){$(id).disabled=true;$(id).title='Unavailable in the 2D compatibility view';}
  document.querySelector('.fovControl').hidden=true;
  $('collisionNow').textContent='Loading recorded collision status…';
  $('collisionNow').nextElementSibling.textContent='Recorded CAD contacts are replayed here; the 2D arrow gives no clearance verdict. Ignored overlap previews require the 3D view.';
  $('recordStatus').textContent='Recording requires the 3D renderer. Real video labeling is available in Real Playback.';
  $('selection').innerHTML='<option value="robot">Robot / odometry center</option>';
  $('selectionEvidence').textContent='The triangle is a heading marker, not a measured robot footprint. Route, heading, timestamps, lift and object positions come from the same simulation used by 3D Playback.';
  let run,token,index=0,time=0,playing=false,last=0,zoom=false,busy=false,metrics=[],charts;
  let workspace=document.querySelector('[data-workspace][aria-selected=true]')?.dataset.workspace??'playback';
  const dl=(id,rows)=>{$(id).innerHTML=rows.map(([k,v])=>`<dt>${esc(k)}</dt><dd>${esc(v)}</dd>`).join('');};
  function pause(){playing=false;$('play').textContent='Play';}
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
    ctx.font='11px system-ui';ctx.fillStyle='#b6c9d7';ctx.textAlign='center';ctx.fillText('+Y / 0°',w/2,Math.max(100,tl.y-9));
    const color=v=>({red:'#ed7777',blue:'#6bafff',yellow:'#f3cf75',neutral:'#c2cbd1'}[v]??'#c2cbd1');
    for(const g of run.field.goals){const q=p(g.x,g.y),s=run.field.dimensions.goalBase*scale;ctx.strokeStyle=color(g.color);ctx.lineWidth=2;ctx.strokeRect(q.x-s/2,q.y-s/2,s,s);ctx.fillStyle=color(g.color);ctx.fillText(g.id,q.x,q.y-s/2-4);}
    for(const l of run.field.loaders){const q=p(l.x,l.y);ctx.fillStyle=color(l.color);ctx.fillRect(q.x-4,q.y-4,8,8);}
    for(const t of run.field.toggles??[]){const v=noseVector(t.heading??0),d=run.field.dimensions.toggleLength/2;line([[t.x-v.x*d,t.y-v.y*d],[t.x+v.x*d,t.y+v.y*d]],'#bbc4ce',3);}
    for(let k=0;k<run.objectIds.length;k++){const xyz=run.objectStates[index]?.[k];if(!xyz)continue;const q=p(xyz[0],xyz[1]),o=run.field.objects.find(o=>o.id===run.objectIds[k]);ctx.fillStyle=color(o?.color);ctx.beginPath();ctx.arc(q.x,q.y,Math.max(2,1.5*scale),0,2*Math.PI);ctx.fill();}
    if($('trail').checked)line(run.frames.filter((_,i)=>i%4===0||i===run.frames.length-1).map(f=>[f.x,f.y+offset]),'#68d4e7',1.5);
    const q=p(f.x,f.y+offset);ctx.save();ctx.translate(q.x,q.y);ctx.rotate(f.heading*Math.PI/180);ctx.fillStyle=f.contacts?.length?'#ff5353':'#96edfa';ctx.strokeStyle='#101922';ctx.lineWidth=2;
    ctx.beginPath();ctx.moveTo(0,-12);ctx.lineTo(8,9);ctx.lineTo(0,5);ctx.lineTo(-8,9);ctx.closePath();ctx.fill();ctx.stroke();ctx.restore();
    if(f.grip){const g=p(f.grip[0],f.grip[1]);ctx.fillStyle='#ffb457';ctx.beginPath();ctx.arc(g.x,g.y,3,0,2*Math.PI);ctx.fill();}
  }
  function updateMetrics(){
    if(!run)return;const m=metrics[index];$('metricsTime').textContent=fmt(time/1000,' s');
    $('speedNow').textContent=fmt(m?.speed,' in/s');$('angularNow').textContent=fmt(m?.angular,' °/s');$('accelNow').textContent=fmt(m?.acceleration,' in/s²');
    if(workspace==='metrics')charts.draw(run.frames[index].t);
  }
  function show(i){
    if(!run)return;index=Math.max(0,Math.min(run.frames.length-1,i));const f=run.frames[index];time=f.t;
    $('timeline').value=index;$('timeline').setAttribute('aria-valuetext',`${time/1000} seconds`);
    $('clock').textContent=`${(time/1000).toFixed(3)} / ${(run.frames.at(-1).t/1000).toFixed(3)} s`;
    $('poseHud').textContent=`X ${fmt(f.x)} · Y ${fmt(f.y+(run.settings.routeOffsetY??0))} in · ${fmt(f.heading)}°`;
    $('heightNow').textContent=fmt(f.height,' in');$('heightTarget').textContent=`Target ${fmt(f.targetHeight,' in')}`;
    $('clawNow').textContent=f.clawClosed?'Closed':'Open';$('heldNow').textContent=f.heldIds?.length?`Holding ${f.heldIds.length} objects`:'No object held';
    $('collisionNow').textContent=run.settings.robotCollisions==='fixed'?
      (f.contacts?.length?`Recorded blocking contact: ${[...new Set(f.contacts.map(c=>c.obstacleId))].join(', ')}`:'Fixed-field response on · no recorded contact at this frame'):
      'Collision response off · legacy recording / comparison';
    $('collisionNow').classList.toggle('contact',!!f.contacts?.length);
    dl('robotNow',[['Field position',`${fmt(f.x)}, ${fmt(f.y+(run.settings.routeOffsetY??0))} in`],['Nose heading',fmt(f.heading,'°')],['Lift state',f.liftState],['View','2D · same simulated frames']]);
    dl('selectionValues',[['Left / right output',`${fmt(f.left)} / ${fmt(f.right)}`]]);
    dl('mechanismValues',[['Carriage height',fmt(f.height,' in')],['Lift command',fmt(f.liftMv/1000,' V')],['Claw command',f.clawClosed?'Closed':'Open']]);
    const motion=run.motions.find(m=>time>=m.start&&time<=m.end);$('activeCommand').textContent=motion?`${motion.kind} · line ${motion.line} · ${time<motion.end?'RUNNING':motion.exit}`:`line ${f.line} · ${f.liftState}`;
    document.querySelector('#code .active')?.classList.remove('active');$(`line-${f.line}`)?.classList.add('active');
    $('previousFrame').disabled=index===0;$('nextFrame').disabled=index===run.frames.length-1;updateMetrics();draw();
  }
  function seek(t){pause();show(frameAt(run.frames,t));}
  function tabs(attr,id){document.querySelectorAll(`[${attr}]`).forEach(b=>{const on=b.getAttribute(attr)===id;b.setAttribute('aria-selected',on);b.tabIndex=on?0:-1;$(b.getAttribute(attr)).hidden=!on;});}
  function switchWorkspace(id){pause();if(id!=='real')realPlayback.pause();workspace=id;tabs('data-workspace',id);document.querySelector('footer').hidden=id==='real';draw();updateMetrics();}
  document.querySelectorAll('[data-workspace]').forEach(b=>b.onclick=()=>switchWorkspace(b.dataset.workspace));
  document.querySelectorAll('[data-tab]').forEach(b=>b.onclick=()=>tabs('data-tab',b.dataset.tab));
  document.querySelectorAll('[role=tablist]').forEach(list=>list.addEventListener('keydown',e=>{
    const ts=[...list.querySelectorAll('[role=tab]')].filter(t=>!t.disabled),i=ts.indexOf(document.activeElement);if(i<0)return;
    const n=e.key==='ArrowRight'?(i+1)%ts.length:e.key==='ArrowLeft'?(i+ts.length-1)%ts.length:e.key==='Home'?0:e.key==='End'?ts.length-1:null;
    if(n==null)return;e.preventDefault();e.stopPropagation();ts[n].click();ts[n].focus();
  }));
  $('fit').onclick=()=>{zoom=false;draw();};$('focus').onclick=$('inspectFocus').onclick=()=>{zoom=true;draw();};$('trail').onchange=draw;
  $('play').onclick=()=>{if(!run)return;if(index===run.frames.length-1)show(0);playing=!playing;last=performance.now();$('play').textContent=playing?'Pause':'Play';};
  $('previousFrame').onclick=()=>{pause();show(index-1);};$('nextFrame').onclick=()=>{pause();show(index+1);};$('timeline').oninput=()=>{pause();show(+$('timeline').value);};
  const jump=dir=>{if(!run)return;const events=run.events.filter(e=>['motion-start','lift-start','delay','claw'].includes(e.type));const e=dir>0?events.find(e=>e.t>time):events.findLast(e=>e.t<time);if(e)seek(e.t);};
  $('previousCommand').onclick=()=>jump(-1);$('nextCommand').onclick=()=>jump(1);$('nextRelease').onclick=()=>{const e=run?.events.find(e=>e.type==='release'&&e.t>time);if(e)seek(e.t);};
  $('metricsShortcut').onclick=()=>switchWorkspace('metrics');
  window.addEventListener('keydown',e=>{if(!run||busy||['INPUT','SELECT','TEXTAREA','BUTTON','SUMMARY','VIDEO'].includes(e.target.tagName))return;if(workspace==='real'){realPlayback.keyboard(e);return;}if(e.code==='Space'){e.preventDefault();$('play').click();}if(e.key==='ArrowRight'){e.preventDefault();$('nextFrame').click();}if(e.key==='ArrowLeft'){e.preventDefault();$('previousFrame').click();}if(e.key.toLowerCase()==='f')$('fit').click();});
  document.addEventListener('visibilitychange',()=>{if(document.hidden)pause();});
  function restore(){
    $('routine').value=run.routine;$('preset').value=run.settings.preset;
    for(const [k,v]of Object.entries(run.settings)){const el=$(k);if(el)el.type==='checkbox'?el.checked=v:el.value=v;}
    $('robotCollisions').value=run.settings.robotCollisions??'off';syncCollisionControl();
    Object.assign($('rotateField90'),rotationToggleState(run.settings.fieldRotationDeg??0));$('pending').hidden=true;
    $('configStatus').textContent='Settings match this playback.';
  }
  function load(next){
    if(!next.frames?.length)throw Error('Simulator returned no frames.');
    run=next;pause();metrics=deriveMetrics(run.frames);charts=createCharts(run.frames,metrics,seek);realPlayback.setRun(run);
    $('timeline').max=run.frames.length-1;$('duration').textContent=fmt(run.frames.at(-1).t/1000,' s');$('timeLimit').textContent='2D compatibility · recorded simulation timestamps';
    $('sourceName').textContent=run.sourceName;$('code').innerHTML=run.source.split('\n').map((s,i)=>`<span class="line" id="line-${i+1}"><span class="ln">${i+1}</span>${esc(s)}</span>`).join('');
    $('events').innerHTML=run.events.map(e=>`<button class="event" data-time="${e.t}"><span class="stamp">${(e.t/1000).toFixed(3)} s · line ${e.line}</span>${esc(e.text)} ${esc(e.state)}</button>`).join('');
    const checks=timeoutWarnings(run.warnings);
    $('warningCount').textContent=checks.length;$('warningsList').innerHTML=checks.map(e=>`<button class="warning" data-time="${e.t}"><span class="stamp">${(e.t/1000).toFixed(3)} s · ${esc(e.code)}${e.line?' · line '+e.line:''}</span>${esc(e.text)}</button>`).join('')||'<p>No timeouts recorded.</p>';
    for(const el of document.querySelectorAll('[data-time]'))el.onclick=()=>seek(+el.dataset.time);
    for(const el of document.querySelectorAll('#code .line'))el.onclick=()=>{const e=run.events.find(e=>e.line===+el.id.slice(5));if(e)seek(e.t);};
    $('peakSpeed').textContent=fmt(finitePeak(metrics,'speed'),' in/s');
    dl('modelDetails',[['View','2D compatibility; recorded CAD contacts'],['Motion data','Same saved simulation frames'],['Field inside',fmt(run.field.dimensions.inside,' in')],['Field rotation',fmt(run.field.rotationDeg,'°')]]);
    $('buildStatus').textContent=`${run.complete?'Route executed':'Partial run'} · ${run.motions.length} motions · 2D (WebGL unavailable)`;
    restore();show(0);
  }
  const dirty=()=>{$('pending').hidden=false;$('configStatus').textContent='Unapplied edits · current playback is unchanged.';};
  function syncCollisionControl(){const fixed=$('robotCollisions').value==='fixed';$('matchloaderDock').disabled=fixed;if(fixed)$('matchloaderDock').checked=false;}
  $('robotCollisions').onchange=()=>{syncCollisionControl();dirty();};
  $('configForm').oninput=dirty;$('discardSettings').onclick=restore;
  $('rotateField90').onchange=()=>{$('fieldRotationDeg').value=$('rotateField90').checked?90:0;dirty();};
  $('fieldRotationDeg').onchange=()=>{Object.assign($('rotateField90'),rotationToggleState(+$('fieldRotationDeg').value));dirty();};
  const preset=()=>{$('fieldRotationDeg').value=defaultFieldRotation($('preset').value);Object.assign($('rotateField90'),rotationToggleState(+$('fieldRotationDeg').value));dirty();};
  $('preset').onchange=preset;$('routine').onchange=()=>{
    const routine=$('routine').value,p=routineFieldPreset(routine);if(p){$('preset').value=p;preset();}
    for(const [key,value]of Object.entries(routineFrameSettings(routine))){const el=$(key);el.type==='checkbox'?el.checked=value:el.value=value;}
    dirty();
  };
  async function rebuild(){
    if(busy||!run)return;if(!$('configForm').checkValidity()){switchWorkspace('configuration');$('configForm').reportValidity();return;}
    const settings={...run.settings};for(const k of Object.keys(settings)){const el=$(k);if(el)settings[k]=el.type==='checkbox'?el.checked:el.type==='number'?Number(el.value):el.value;}
    settings.fieldRotationDeg=+$('fieldRotationDeg').value;settings.preset=$('preset').value;settings.robotCollisions=$('robotCollisions').value;
    busy=true;pause();$('simulate').disabled=$('apply').disabled=true;$('loading').hidden=false;
    try{const res=await fetch('/api/simulate',{method:'POST',headers:{'Content-Type':'application/json','X-Sim-Token':token},body:JSON.stringify({routine:$('routine').value,settings})});const data=await res.json();if(!res.ok||data.error)throw Error(data.error??'Simulation failed');load(data.run);}
    catch(e){$('buildStatus').textContent=`Rebuild failed: ${e.message} · previous run retained`;}
    finally{busy=false;$('simulate').disabled=$('apply').disabled=false;$('loading').hidden=true;}
  }
  $('simulate').onclick=rebuild;$('configForm').onsubmit=e=>{e.preventDefault();rebuild();};
  function download(name,data){const url=URL.createObjectURL(new Blob([JSON.stringify(data)],{type:'application/json'})),a=document.createElement('a');a.href=url;a.download=name;a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);}
  $('exportRun').onclick=()=>download(`${run.routine}-playback.json`,run);$('exportInventory').onclick=()=>download('field-inventory.json',run.field);
  new ResizeObserver(()=>{draw();updateMetrics();}).observe(viewport);new ResizeObserver(updateMetrics).observe($('metrics'));
  new ResizeObserver(()=>{document.querySelector('.modelBadge').style.top=`${document.querySelector('.viewbar').offsetHeight+24}px`;}).observe(document.querySelector('.viewbar'));
  function animate(now){
    if(playing&&run){const next=Math.min(run.frames.at(-1).t,time+Math.min(100,now-last)*+$('speed').value);show(frameAt(run.frames,next));time=next;if(index===run.frames.length-1)pause();}
    last=now;requestAnimationFrame(animate);
  }
  try{const data=await initialState;token=data.token;$('routine').innerHTML=data.routines.map(r=>`<option value="${esc(r)}">${esc(routineLabel(r))}</option>`).join('');load(data.run);requestAnimationFrame(animate);}
  catch(e){$('buildStatus').textContent=`Playback failed: ${e.message}`;$('buildStatus').classList.add('error');}
}
