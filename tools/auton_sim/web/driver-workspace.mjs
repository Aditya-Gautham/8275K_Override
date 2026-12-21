import {createDriverInput,bindDriverControls} from './driver-input.mjs';
import {createDriverModel} from './driver-model.mjs';
import {connectDriverPad} from './driver-connection.mjs';
import {rig} from './mechanism-pose.mjs';

const $=id=>document.getElementById(id);
export function createDriverWorkspace({flat=false}={}) {
  const practiceDefaults={config:{},settings:{}};
  const scene=$('driverScene'), input=createDriverInput();
  const keys=[...document.querySelectorAll('#driver [data-key]')];
  const views=[...document.querySelectorAll('[data-driver-view]')];
  let active=false, dirty=true, model, source, view, pending, unbind, last, request, pad, profile;
  let generation=0, modelProfile;
  const invalidate=()=>{dirty=true;};
  function markView(name){
    for(const button of views)button.setAttribute('aria-pressed',button.dataset.driverView===name);
  }
  function camera(name){ markView(name);view?.preset(name); }
  for(const button of views)button.onclick=()=>camera(button.dataset.driverView);
  new ResizeObserver(()=>{if(active)view?.resize();}).observe(scene);

  function readouts(s){
    const label=(id,text,live=false)=>{
      const el=$(id);
      if(el.textContent!==text)el.textContent=text;
      el.classList.toggle('live',live);
    };
    label('driverSpeed',Math.abs(s.speed).toFixed(1)+' in/s');
    label('driverHeading',((Math.round(s.heading)%360+360)%360)+'°');
    label('driverHeight',s.halfOnly?'P20 only':s.homing?'Homing':s.height.toFixed(1)+' in',!!s.halfMv);
    const moving=s.jawAngle!==s.jawTarget;
    label('driverClaw',moving?(s.jawAngle<s.jawTarget?'Opening':'Closing'):
      s.jawAngle===0?'Closed':s.jawAngle===rig.openAngle?'Open':'Held',moving);
    label('driverArms',s.deployed>=.999?'Down':s.deployed<=.001?'Up':'Mid',s.deployed>.001);
    label('driverArmAction',s.deployed>=.5?'Raise':'Deploy');
    const live=pad?.sample;
    const highlights=live && {KeyW:live.throttle>.08,KeyS:live.throttle<-.08,KeyD:live.turn>.08,
      KeyA:live.turn<-.08,ArrowUp:live.raise,ArrowDown:live.lower,KeyC:live.r1,KeyO:live.r2,KeyB:live.home};
    for(const key of keys){
      const code=key.dataset.key;
      key.classList.toggle('held',highlights?.[code]??input.pressed(code));
      key.classList.toggle('latched',(code==='KeyB'&&s.homing)||(code==='KeyC'&&s.clawDrive>0));
      if(code==='KeyT')key.setAttribute('aria-pressed',s.deployed>=.5);
    }
  }
  function stop(){
    input.clear();
    pad?.clear();
    model?.stop();
    last=performance.now();
    invalidate();
  }
  function reset(){
    stop();
    model.reset();
    camera('orbit');
  }
  function controls(){
    if(!pad?.reserved)return input.read();
    return pad.sample?{...pad.sample,toggle:input.pressed('KeyT')}:{};
  }
  function advance(){
    const now=performance.now(),dt=(now-last)/1000;
    last=now;
    const {x,y,heading,height,jawAngle,jawTarget,deployed,speed,homing,halfOnly,clawDrive}=model.state;
    const s=model.step(controls(),Math.min(dt,.1));
    if(x!==s.x||y!==s.y||heading!==s.heading||height!==s.height||halfOnly!==s.halfOnly||
       jawTarget!==s.jawTarget||clawDrive!==s.clawDrive||
       jawAngle!==s.jawAngle||deployed!==s.deployed||speed!==s.speed||homing!==s.homing)invalidate();
  }
  function change(mutate){
    advance();
    mutate();
    model.step(controls(),0);
    invalidate();
  }
  function tick(){
    if(!active)return;
    const previous=pad.sample;
    const current=pad.poll();
    if(current && (!previous || ['raise','lower','home','r1','r2'].some(k=>current[k]!==previous[k])))invalidate();
    advance();
    if(dirty){
      view.render(model.state);
      readouts(model.state);
      dirty=false;
    }
    request=requestAnimationFrame(tick);
  }
  async function mount(run,owner){
    let result;
    if(!flat){
      try{
        const {createDriverView}=await import('./driver-view.mjs');
        result=await createDriverView(scene,run,invalidate,()=>markView(''));
      }catch(error){
        console.warn('Driver CAD unavailable; using top view.',error);
        flat=true;
      }
    }
    if(flat){
      const {createDriverPlan}=await import('./driver-plan.mjs');
      result=createDriverPlan(scene,run);
    }
    if(source!==owner){result.dispose();return null;}
    $('driverViews').hidden=$('driverHint').hidden=flat;
    $('driverFlat').hidden=!flat;
    return result;
  }
  async function enter(run=practiceDefaults){
    if(active)return;
    active=true;
    const ticket=++generation;
    if(!location.hash)history.replaceState(history.state,'','#driver');
    $('driverLoading').hidden=false;
    $('driverLoading').textContent='Loading robot…';
    if(!profile){
      try{
        const response=await fetch('/api/driver/profile');
        if(response.ok)profile=await response.json();
      }catch{ /* Keyboard practice is still usable without the C++ profile. */ }
      if(!active||ticket!==generation)return;
    }
    const practice={config:{bottomHeightIn:6,...run.config,...profile?.config},settings:run.settings};
    if(source!==run || modelProfile!==profile){
      modelProfile=profile;
      source=run;
      model=createDriverModel(practice,profile);
      view?.dispose();
      view=null;
      pending=null;
      markView('orbit');
    }
    if(!view){
      const loading=pending??=mount(practice,run);
      try{
        const candidate=await loading;
        if(loading!==pending||!candidate)return;
        view=candidate;
      }catch(error){
        if(loading!==pending)return;
        pending=null;
        $('driverLoading').textContent='Driver view unavailable: '+error.message;
        return;
      }
    }
    if(!active||ticket!==generation||unbind)return;
    $('driverLoading').hidden=true;
    view.resize();
    pad=connectDriverPad({profile,stop,invalidate});
    unbind=bindDriverControls({input,change,stop,reset});
    last=performance.now();
    dirty=true;
    tick();
  }
  function leave(){
    if(!active)return;
    active=false;
    if(location.hash==='#driver')history.replaceState(history.state,'',location.pathname+location.search);
    cancelAnimationFrame(request);
    unbind?.();unbind=null;
    pad?.dispose();pad=null;
    stop();
  }
  return {enter,leave};
}
