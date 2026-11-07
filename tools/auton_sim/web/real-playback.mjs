import {snapshot,sameRun,newSession,hasLabels,sameVideo,validateSession,editLabel,title,comparison,csv} from './real-playback-model.mjs';

export function createRealPlayback() {
  const $=id=>document.getElementById(id), video=$('realVideo'), key='8275k.real-playback.v1';
  let session=null,current=null,index=0,url=null,loaded=null,undo=null,ready=false;
  const seconds=t=>t===null?'—':`${t.toFixed(3)} s`;
  const message=(text,error=false)=>{$('realStatus').textContent=text;$('realStatus').classList.toggle('error',error);};
  try {const saved=localStorage.getItem(key);if(saved)session=validateSession(JSON.parse(saved));}
  catch {message('Saved draft could not be loaded. Import a downloaded labels file, or start a new run.',true);}
  function persist() {
    try {localStorage.setItem(key,JSON.stringify(session));$('realSaveState').textContent='Labels autosaved in this browser · download a copy to share.';}
    catch {$('realSaveState').textContent='Browser storage unavailable. Download labels before leaving.';}
  }
  function commit(next,text) {undo=structuredClone(session);session=next;persist();render();message(text);}
  function drawClock() {
    $('realClock').textContent=`${(video.currentTime||0).toFixed(3)} / ${ready?video.duration.toFixed(3):'—'} s`;
    $('realTimeline').value=video.currentTime||0;$('realPlay').textContent=video.paused?'Play video':'Pause video';
  }
  function render() {
    $('realChoose').disabled=!session;
    const matched=ready&&sameVideo(loaded,session?.video), m=session?.sim.motions[index], l=session?.labels[index];
    $('realEmpty').hidden=ready;
    for(const id of ['realPlay','realBack','realForward','realTimeline','realSpeed'])$(id).disabled=!ready;
    for(const id of ['realStart','realEnd','realStartInput','realEndInput'])$(id).disabled=!matched||!m;
    $('realEnd').disabled=!matched||l?.start===null;
    $('realGoStart').disabled=!matched||l?.start===null;$('realGoEnd').disabled=!matched||l?.end===null;
    $('realSkip').disabled=$('realOutcome').disabled=$('realClear').disabled=!m;
    $('realPrevious').disabled=!m||index===0;$('realNext').disabled=!m||index===session.sim.motions.length-1;
    $('realUndo').disabled=!undo;$('realNew').disabled=!current;
    $('realExport').disabled=$('realCsv').disabled=!session;
    $('realRunNotice').hidden=!session||!current||sameRun(session.sim,current);
    if(!session){$('realSelected').textContent='Load a simulator run first';return;}
    $('realBaseline').textContent=`${session.sim.routine} · ${session.sim.motions.length} moves · source ${session.sim.sourceSha256.slice(0,8)}${session.sim.complete?'':' · PARTIAL simulation'}`;
    $('realVideoName').textContent=loaded?.name??(session.video?`${session.video.name} — choose this video again to resume`:'No video selected');
    $('realProgress').textContent=`${session.labels.filter(l=>l.end!==null).length} / ${session.labels.length} labeled`;
    $('realSelected').textContent=`${index+1}. ${title(m)}`;
    $('realDetail').textContent=`Source line ${m.line} · PID ${m.pidSelector??0} · simulated ${seconds((m.end-m.start)/1000)} · timeout ${seconds(m.timeoutMs/1000)} · sim exit: ${m.exit}`;
    $('realStartInput').value=l.start??'';$('realEndInput').value=l.end??'';
    $('realStartInput').max=$('realEndInput').max=ready?video.duration:999999;
    $('realOutcome').value=l.outcome;
    const c=comparison(m,l);$('realMeasured').textContent=c.real===null?'Mark Start, then End':`${seconds(c.real)} real · ${c.delta>=0?'+':''}${seconds(c.delta)} vs sim`;
    $('realRows').replaceChildren();
    session.sim.motions.forEach((move,i)=>{
      const label=session.labels[i],v=comparison(move,label),tr=document.createElement('tr');tr.classList.toggle('selected',i===index);
      const cell=document.createElement('td'),button=document.createElement('button');button.textContent=`${i+1}. ${title(move)}`;
      button.setAttribute('aria-pressed',i===index);button.onclick=()=>{video.pause();index=i;render();};cell.append(button);tr.append(cell);
      for(const text of [label.skipped?'Not visible':label.end!==null?'Labeled':label.start!==null?'Start marked':'Not labeled',
        seconds(v.sim),seconds(v.real),v.delta===null?'—':`${v.delta>=0?'+':''}${seconds(v.delta)}`,
        `${seconds(move.timeoutMs/1000)} · ${move.exit}`]){const td=document.createElement('td');td.textContent=text;tr.append(td);}
      $('realRows').append(tr);
    });drawClock();
  }
  function change(patch,text) {
    try {commit(editLabel(session,index,patch),text);return true;}catch(e){message(e.message,true);return false;}
  }
  function mark(which) {
    if(!ready||!sameVideo(loaded,session?.video))return;
    video.pause();const at=video.currentTime,n=index+1;
    if(change({[which]:at,skipped:false},`Move ${n}: ${which==='start'?'Start':'End'} marked at ${seconds(at)}.`)&&which==='end'){
      index=Math.min(index+1,session.labels.length-1);render();
    }
  }
  function seek(t){if(ready){video.pause();video.currentTime=Math.max(0,Math.min(video.duration,t));drawClock();}}
  function download(name,data,type) {
    const blobUrl=URL.createObjectURL(new Blob([data],{type})),a=document.createElement('a');a.href=blobUrl;a.download=name;a.click();setTimeout(()=>URL.revokeObjectURL(blobUrl),1000);
  }
  $('realChoose').onclick=()=>$('realFile').click();
  $('realFile').onchange=()=>{
    const file=$('realFile').files[0];$('realFile').value='';if(!file||!session)return;
    const meta={name:file.name,size:file.size,lastModified:file.lastModified};
    if(session.video&&!sameVideo(meta,session.video)&&hasLabels(session)&&!confirm('This is a different video. Clear current labels? Download them first if you want to keep both trials.'))return;
    video.pause();ready=false;loaded=meta;
    if(session.video&&!sameVideo(meta,session.video)){session=newSession(session.sim);index=0;undo=null;persist();}
    if(url)URL.revokeObjectURL(url);url=URL.createObjectURL(file);video.src=url;video.load();
    message('Loading local video…');render();
  };
  video.onloadedmetadata=()=>{
    if(!loaded)return;
    if(!Number.isFinite(video.duration)||video.duration<=0){message('This video has no usable duration. Try an MP4 (H.264) or WebM export.',true);return;}
    const next={...session,video:{...loaded,duration:video.duration}};
    try {session=validateSession(next);ready=true;persist();message('Ready. Choose move 1, pause at its first visible movement, and mark Start.');}
    catch(e){message(`Saved marks do not fit this video: ${e.message}`,true);}
    $('realTimeline').max=video.duration;video.playbackRate=Number($('realSpeed').value);render();
  };
  video.onerror=()=>{ready=false;message('Cannot decode this video. Try MP4 (H.264) or WebM; your saved labels are retained.',true);render();};
  video.ontimeupdate=video.onseeked=video.onplay=video.onpause=video.onended=drawClock;
  $('realPlay').onclick=()=>{if(!ready)return;if(video.paused)video.play().catch(e=>message(e.message,true));else video.pause();};
  $('realBack').onclick=()=>seek(video.currentTime-.05);$('realForward').onclick=()=>seek(video.currentTime+.05);
  $('realTimeline').oninput=()=>seek(Number($('realTimeline').value));$('realSpeed').onchange=()=>{video.playbackRate=Number($('realSpeed').value);};
  $('realStart').onclick=()=>mark('start');$('realEnd').onclick=()=>mark('end');
  for(const [id,field] of [['realStartInput','start'],['realEndInput','end']])$(id).onchange=()=>{
    if(!ready)return;const value=$(id).value;
    if(value===''||!change({[field]:Number(value),skipped:false},'Timestamp updated.'))render();
  };
  $('realGoStart').onclick=()=>seek(session.labels[index].start);$('realGoEnd').onclick=()=>seek(session.labels[index].end);
  $('realOutcome').onchange=()=>change({outcome:$('realOutcome').value},'Observed outcome saved.');
  $('realPrevious').onclick=()=>{video.pause();index--;render();};$('realNext').onclick=()=>{video.pause();index++;render();};
  $('realSkip').onclick=()=>{if(change({start:null,end:null,outcome:'unknown',skipped:true},'Move marked not visible; no duration inferred.')){index=Math.min(index+1,session.labels.length-1);render();}};
  $('realClear').onclick=()=>change({start:null,end:null,skipped:false,outcome:'unknown'},'Selected move cleared.');
  $('realUndo').onclick=()=>{if(undo){session=undo;undo=null;persist();render();message('Last edit undone.');}};
  $('realNew').onclick=()=>{
    if(!current||hasLabels(session??newSession(current))&&!confirm('Start labels for the current simulator run? Existing labels will be cleared. Download them first to keep this trial.'))return;
    session=newSession(current);if(ready)session.video={...loaded,duration:video.duration};index=0;undo=null;persist();render();message('Using the current simulator motion series.');
  };
  $('realExport').onclick=()=>download('real-playback-labels.json',JSON.stringify(session,null,2),'application/json');
  $('realCsv').onclick=()=>download('real-playback-times.csv',csv(session),'text/csv');
  $('realImport').onclick=()=>$('realLabelsFile').click();
  $('realLabelsFile').onchange=async()=>{
    const file=$('realLabelsFile').files[0];$('realLabelsFile').value='';if(!file)return;
    try {
      if(file.size>2_000_000)throw Error('Labels file is too large (2 MB maximum). Choose the labels JSON, not a video or full simulation export.');
      const next=validateSession(JSON.parse(await file.text()));
      if(session&&hasLabels(session)&&!confirm('Replace current labels with this file? Download your current trial first if needed.'))return;
      video.pause();undo=session;session=next;index=0;
      if(!sameVideo(loaded,session.video)){ready=false;loaded=null;video.removeAttribute('src');video.load();if(url)URL.revokeObjectURL(url);url=null;}
      persist();render();message('Labels imported. Choose the matching video to resume.');
    }catch(e){message(e.message,true);}
  };
  window.addEventListener('beforeunload',()=>{if(url)URL.revokeObjectURL(url);});
  document.addEventListener('visibilitychange',()=>{if(document.hidden)video.pause();});
  return {setRun(run){
    try {current=snapshot(run);if(!session){session=newSession(current);persist();}}
    catch(e){current=null;message(e.message,true);}render();
  },pause(){video.pause();},
    keyboard(e){if(e.code==='Space'){e.preventDefault();$('realPlay').click();}if(e.key==='ArrowLeft'){e.preventDefault();seek(video.currentTime-.05);}if(e.key==='ArrowRight'){e.preventDefault();seek(video.currentTime+.05);}}};
}
