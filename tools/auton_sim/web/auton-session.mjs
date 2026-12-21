import {routineLabel,rotationToggleState} from './field-settings.mjs';
import {defaultGripOffsetZ} from './mechanism-pose.mjs';

const $=id=>document.getElementById(id);

// Listing the source functions is cheap. A fresh VS Code session does not need
// to build Elims (or overwrite the last saved run) to offer a different route.
export async function fetchSession(request=fetch){
  let response=await request('/api/session');
  // A task started before this update still serves the previous API.
  if(response.status===404)response=await request('/api/state');
  const data=await response.json();
  if(!response.ok||data.error)throw Error(data.error||'Could not load routines. Restart the VS Code simulator task.');
  if(!data.routines?.length)throw Error('No autonomous routines found in the configured source file.');
  if(!data.routines.includes(data.routine))data.routine=data.routines[0];
  return data;
}

export async function simulateRoute(session,routine,settings,request=fetch,{preview=false}={}){
  if(routine==='soloAWP'&&session.settings?.opticalToggle===undefined)
    throw Error('This tab is connected to an older simulator without Solo AWP support. Run the VS Code simulator task again and use the tab it opens.');
  if(preview&&!session.buildStatusSupported)throw Error('Restart the VS Code simulator task to use Quick Preview.');
  const response=await request('/api/simulate',{
    method:'POST',headers:{'Content-Type':'application/json','X-Sim-Token':session.token},
    body:JSON.stringify({routine,settings,...(preview?{preview:true}:{})})
  });
  if(response.status===403)throw Error('Simulator restarted. Reload this page to reconnect.');
  const data=await response.json();
  if(!response.ok||data.error)throw Error(data.error||'Simulation failed.');
  if(!data.run?.frames?.length)throw Error('Simulator returned no frames.');
  return data.run;
}

export function playbackSourceChanged(run,saved){
  return Boolean(run&&saved&&(run.sourceName!==saved.sourceName||run.sourceSha256!==saved.sourceSha256));
}

export function watchSavedSource(session,getRun){
  const status=$('savedSource');
  const update=saved=>{
    const run=getRun(),changed=playbackSourceChanged(run,saved);
    status.hidden=!saved;
    if(!saved)return;
    status.textContent=changed?'Code changed':run?.preview?'Quick preview · no physics':`Saved ${saved.sourceSha256.slice(0,8)}`;
    status.classList.toggle('staleSource',changed);
    status.title=`${saved.sourceName}\nSaved: ${saved.sourceSha256.slice(0,8)}`+
      (run?` · Playback: ${run.sourceSha256.slice(0,8)}`:'')+
      (changed?'\nPlayback is older. Simulate or Quick Preview to rebuild.':'\nSave edits in VS Code before rebuilding.');
  };
  let saved=session.savedSource,busy=false;
  async function refresh(){
    if(!session.buildStatusSupported||busy||document.hidden)return;
    busy=true;
    try{
      const response=await fetch('/api/source',{signal:AbortSignal.timeout(2000)});
      if(response.ok)saved=await response.json();
    }catch{/* Retain last confirmed status while the server restarts. */}
    finally{busy=false;update(saved);}
  }
  const timer=setInterval(refresh,4000);
  window.addEventListener('focus',refresh);
  window.addEventListener('pagehide',()=>clearInterval(timer),{once:true});
  update(saved);
  return ()=>{update(saved);return refresh();};
}

export async function rebuildPlayback(session,routine,settings,preview,load){
  const overlay=$('loading'),start=performance.now();
  let phase=preview?'Preparing quick preview':'Reading saved source',polling=false,finished=false;
  const render=()=>{overlay.textContent=`${phase}… ${Math.floor((performance.now()-start)/1000)} s`;};
  async function tick(){
    render();
    if(polling||finished||!session.buildStatusSupported)return;
    polling=true;
    try{
      const response=await fetch('/api/build',{signal:AbortSignal.timeout(1600)});
      if(response.ok){
        const status=await response.json();
        if(!finished&&status.active){phase=status.phase;render();}
      }
    }catch{/* The build request reports failures directly. */}
    finally{polling=false;}
  }
  const timer=setInterval(tick,750);
  render();
  try{
    const run=await simulateRoute(session,routine,settings,undefined,{preview});
    finished=true;phase='Loading playback';render();
    await load(run);
  }finally{finished=true;clearInterval(timer);}
}

export function prepareControls(session){
  $('routine').replaceChildren(...session.routines.map(name=>new Option(routineLabel(name),name)));
  $('quickPreview').hidden=!session.buildStatusSupported;
  $('tab-driver').disabled=false;
  if(session.run)return;
  $('autonPicker').append(document.querySelector('.runControls'));
  $('autonStart').hidden=false;
  $('tab-metrics').disabled=$('tab-recording').disabled=true;
  $('simulate').disabled=$('apply').disabled=false;
  $('buildStatus').textContent='';
}

export function showPlaybackControls({recording=true}={}){
  if($('autonStart').hidden)return;
  $('autonStart').hidden=true;
  document.querySelector('.workspaces').before(document.querySelector('.runControls'));
  $('tab-metrics').disabled=false;
  $('tab-recording').disabled=!recording;
}

export function restoreForm(state){
  $('routine').value=state.routine;
  const settings=state.requestedSettings??state.settings;
  for(const [key,value]of Object.entries(settings)){
    const el=$(key);
    if(el)el.type==='checkbox'?el.checked=value:el.value=value;
  }
  // An already-running VS Code server may still hold a pre-update replay.
  // Use the new mount on the next simulation, never rewrite recorded poses.
  if(state.physics?.matchloadSupply==='unlimited-instant'&&state.settings.gripOffsetZ===0&&
     !state.settings.gripOffsetMeasured&&$('gripOffsetZ'))$('gripOffsetZ').value=defaultGripOffsetZ;
  $('robotCollisions').value=settings.robotCollisions??'off';
  Object.assign($('rotateField90'),rotationToggleState(settings.fieldRotationDeg??0));
  $('pending').hidden=true;
}

export function readForm(state){
  const settings={...(state.requestedSettings??state.settings)};
  for(const key of Object.keys(settings)){
    const el=$(key);
    if(el)settings[key]=el.type==='checkbox'?el.checked:typeof settings[key]==='number'?Number(el.value):el.value;
  }
  return settings;
}
