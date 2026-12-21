import {contactEpisodes} from './route-data.mjs';

const $=id=>document.getElementById(id);
export function clockLabel(ms) {
  const t=Math.round(ms);
  return Math.floor(t/60000)+':'+String(Math.floor(t/1000)%60).padStart(2,'0')+'.'+String(t%1000).padStart(3,'0');
}

export function contactLabel(id) {
  const wall=/^wall-([XY])-(-?1)$/.exec(id);
  return wall ? (wall[2]==='1'?'+':'−')+wall[1]+' wall' : id;
}

export function motionCue(motion,t) {
  const finished=t>=motion.end;
  if(motion.kind!=='DOCK')return `${motion.kind} · line ${motion.line} · ${finished?motion.exit:'RUNNING'}`;
  const gap=finished&&Number.isFinite(motion.dockGapMm)?` · ${Math.round(motion.dockGapMm)} mm sim`:'';
  const state=finished?(motion.exit==='EARLY_EXIT'?'RANGE REACHED':motion.exit):'RUNNING';
  return `P10 DOCK · line ${motion.line}${gap} · ${state}`;
}

export function playbackTelemetry(run,metrics,seek) {
  const total=run.frames.at(-1).t||1;
  const episodes=contactEpisodes(run.frames), fixed=run.settings.robotCollisions==='fixed';
  const fit=run.config.startFit;
  const timeline=$('timeline'), hint=$('scrubHint');
  timeline.max=run.frames.at(-1).t;
  timeline.oninput=()=>seek(+timeline.value);
  // Native range steps are milliseconds; arrow keys should step real frames.
  timeline.onkeydown=e=>{
    if(!['ArrowLeft','ArrowRight','ArrowDown','ArrowUp'].includes(e.key))return;
    e.preventDefault();
    $(e.key==='ArrowRight'||e.key==='ArrowUp'?'nextFrame':'previousFrame').click();
  };
  $('restart').onclick=()=>seek(0);
  $('duration').textContent=clockLabel(+timeline.max);
  $('duration').title=(+timeline.max/1000).toFixed(3)+' seconds';
  $('buildDetails').textContent='Source '+run.sourceSha256.slice(0,8)+' · '+run.motions.length+' motions';
  $('motionCount').textContent=run.events.filter(e=>e.type!=='collision').length;
  $('contactCount').textContent=fixed?episodes.length:'Off';
  $('contactCount').title=fit?'Starting position adjusted to fit wall':'Recorded contacts';
  const impacts=$('impactList');
  impacts.replaceChildren();
  const impactButtons=[];
  for(const e of episodes) {
    const button=document.createElement('button'), stamp=document.createElement('span');
    button.textContent=contactLabel(e.id);
    stamp.textContent=clockLabel(e.t);
    button.title='Jump to '+(e.t/1000).toFixed(3)+' s · '+(e.end-e.t)+' ms contact';
    button.append(stamp);
    button.onclick=()=>seek(e.t);
    impactButtons.push(button);
    impacts.append(button);
  }
  timeline.onpointermove=e=>{
    const box=timeline.getBoundingClientRect();
    const x=Math.max(0,Math.min(box.width,e.clientX-box.left));
    const t=Math.round(x/box.width * timeline.max);
    const motion=run.motions.find(m=>m.start<=t&&t<=m.end);
    hint.textContent=clockLabel(t)+(motion?' · '+motion.kind:'');
    hint.hidden=false;
    const mid=hint.offsetWidth/2;
    hint.style.left=Math.max(mid+6-box.left,Math.min(innerWidth-mid-6-box.left,x))+'px';
  };
  timeline.onpointerleave=timeline.onpointercancel=()=>{hint.hidden=true;};
  $('startFit').hidden=!fit;
  if(fit) $('startFit').textContent='Wall fit · start '+['x','y'].filter(k=>fit['d'+k])
    .map(k=>k.toUpperCase()+' '+signed(fit['d'+k])+' in').join(', ');
  $('collisionNote').textContent=fixed?'Drivetrain + aligner · '+episodes.length+' contact'+(episodes.length===1?'':'s')+' in run':'Preview only · no motion response';
  $('collisionSettings').onclick=()=>{$('tab-configuration').click();$('robotCollisions').focus();};
  $('nextContact').disabled=!episodes.length;
  $('nextContact').onclick=()=>{
    const t=+timeline.value;
    const row=episodes.find(e=>e.t>t)??episodes[0];
    if(row)seek(row.t);
  };
  const marks=$('timelineMarks');marks.replaceChildren();
  for(const e of [...run.motions.map(m=>({t:m.start,end:m.start})),...episodes]){
    const mark=document.createElement('i');
    mark.style.left=(100*e.t/total)+'%';
    if(e.id){mark.className='hit';mark.style.width=(100*(e.end-e.t)/total)+'%';}
    marks.append(mark);
  }
  // Use a peak for each column, not a single arbitrary sample per pixel.
  const bins=new Map();
  for(const row of metrics)if(Number.isFinite(row.speed)){
    const x=Math.round(300*row.t/total);
    bins.set(x,Math.max(row.speed,bins.get(x)??0));
  }
  const peak=Math.max(1,...bins.values());
  const trace=[...bins].map(([x,s])=>x+','+(44-41*s/peak).toFixed(1)).join(' L');
  $('speedTrace').setAttribute('d',trace?'M'+trace:'');
  $('speedFill').setAttribute('d',trace?'M0,46 L'+trace+' L300,46 Z':'');
  function signed(n){return (n>0?'+':'')+n.toFixed(2);}
  return index=>{
    const f=run.frames[index], m=metrics[index];
    $('nose').setAttribute('transform','rotate('+f.heading+' 44 44)');
    $('headingRead').textContent=f.heading.toFixed(1)+'°';
    $('xRead').textContent=f.x.toFixed(2);
    $('yRead').textContent=(f.y+(run.settings.routeOffsetY??0)).toFixed(2);
    $('clock').textContent=clockLabel(f.t);
    $('clock').title=(f.t/1000).toFixed(3)+' seconds';
    timeline.value=f.t;
    episodes.forEach((e,i)=>{
      impactButtons[i].classList.toggle('atContact',f.t>=e.t && f.t<=e.end);
    });
    timeline.setAttribute('aria-valuetext',$('clock').title);
    $('velocityRead').textContent=Number.isFinite(m.speed)?m.speed.toFixed(1)+' in/s':'— in/s';
    $('speedCursor').setAttribute('transform','translate('+(300*f.t/total)+' 0)');
    $('timeline').style.setProperty('--played',(100*f.t/total)+'%');
  };
}
