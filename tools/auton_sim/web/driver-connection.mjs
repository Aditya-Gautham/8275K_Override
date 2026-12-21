import {createSetup, isV5, neutralGate, profileKey, setupSteps, validMapping} from './driver-gamepad.mjs';

const $ = id => document.getElementById(id);
const identity = pad => pad.index+':'+profileKey(pad);
const padName = pad => pad.id.split(' (Vendor')[0] || 'Gamepad '+(pad.index+1);
const hints = {
  KeyW:'Left stick up',KeyS:'Left stick down',KeyA:'Right stick left',KeyD:'Right stick right',
  ArrowUp:'L1 · Raise',ArrowDown:'L2 · Lower',KeyB:'B · Home',KeyC:'R1 · Toggle close',KeyO:'R2 · Hold to open'
};

// The USB inventory from the launcher is only a hint. Never report a live
// connection until the browser itself sees a gamepad and its neutral state.
export function connectDriverPad({profile, stop, invalidate}) {
  const guard=neutralGate(), panel=$('padPanel'), list=$('padList'), setup=$('padSetup');
  const prompt=$('padPrompt'), mapButton=$('padMap'), useButton=$('padUse');
  const controls=[...document.querySelectorAll('#driver [data-key]')].filter(b=>hints[b.dataset.key]);
  const keyboardHint=$('driverHint').textContent;
  const originals=controls.map(b=>[b.title,(b.querySelector('kbd')??b).textContent]);
  const caps={KeyW:'↑',KeyS:'↓',KeyA:'←',KeyD:'→',ArrowUp:'L1',ArrowDown:'L2',KeyB:'B',KeyC:'R1',KeyO:'R2'};
  let chosen, map, learn, inventory, manual=false, sample=null, lastStatus;
  const saved=pad=>{
    try {
      const value=JSON.parse(localStorage.getItem(profileKey(pad)));
      if (validMapping(pad,value)) return value;
    } catch { /* Private browsing may disallow storage. */ }
    return null;
  };
  function status(text,live=false){
    if (text===lastStatus)return;
    lastStatus=text;
    $('padLabel').textContent=text;
    setup.dataset.ready=String(live);
    invalidate();
  }
  function mode(controller){
    $('driverSource').textContent=controller?'V5 controller':'Keyboard';
    $('driverHint').textContent=controller?'Brain off · Left stick drives · Right stick turns · R1 toggles close · Hold R2 to open':keyboardHint;
    controls.forEach((b,i)=>{
      b.disabled=controller;
      const key=b.dataset.key,kbd=b.querySelector('kbd');
      b.title=controller?hints[key]:originals[i][0];
      (kbd??b).textContent=controller?caps[key]:originals[i][1];
    });
  }
  function show(open){
    panel.hidden=!open;
    setup.setAttribute('aria-expanded',String(open));
    if (!open) learn=null;
    $('padStep').textContent='';
    inventory=null;
  }
  function clear() {
    guard.reset();
    sample=null;
  }
  function change(pad,binding){
    clear();stop();
    chosen=pad?identity(pad):null;
    map=binding;
    mode(!!map);
    show(false);
    status(map?'Center sticks':'V5 controller');
  }
  function keyboard(){
    manual=true;
    change(null,null);
  }
  function showOptions(pads){
    const signature=JSON.stringify(pads.map(identity));
    if(inventory!==signature){
      inventory=signature;
      const previous=list.value;
      list.replaceChildren(...pads.map(p=>new Option(padName(p),identity(p))));
      if(pads.some(p=>identity(p)===(chosen||previous)))list.value=chosen||previous;
      list.hidden=pads.length<2;
      list.onchange=()=>{learn=null;};
    }
    const selected=pads.find(p=>identity(p)===list.value);
    if(learn && learn.pad!==list.value)learn=null;
    let text;
    if(!profile)text='Controller profile unavailable. Restart the Driver Simulator task in VS Code.';
    else if(!navigator.getGamepads)text='Open this local page in Chrome for gamepad support.';
    else if(!selected)text='Connect the V5 by USB, then tap and release a button.';
    else if(learn){
      const progress=learn.capture(selected);
      if(progress.map){
        try { localStorage.setItem(profileKey(selected),JSON.stringify(progress.map)); } catch {}
        change(selected,progress.map);
        return;
      }
      text=progress.prompt;
      $('padStep').textContent=Math.min(progress.step+1,setupSteps.length)+' / '+setupSteps.length;
    } else text=padName(selected);
    if(prompt.textContent!==text)prompt.textContent=text;
    const canMap=!!profile && !!selected && !learn;
    const binding=canMap && (chosen===list.value && map || saved(selected));
    mapButton.hidden=!canMap;
    useButton.hidden=!binding;
    list.disabled=!!learn;
    if(canMap){
      mapButton.textContent=binding?'Remap':'Map controls';
      mapButton.onclick=()=>{learn={pad:list.value,capture:createSetup()};};
      useButton.onclick=()=>change(selected,binding);
    }
  }
  setup.onclick=()=>{
    if(!panel.hidden){keyboard();return;}
    stop();clear();show(true);
  };
  $('padKeyboard').onclick=keyboard;
  function disconnect(event) {
    if(chosen && identity(event.gamepad)===chosen){
      change(null,null);
      manual=false;
      status('V5 disconnected');
    }
  }
  window.addEventListener('gamepaddisconnected',disconnect);
  function poll(){
    if(!document.hasFocus() || document.hidden){
      if(sample)stop();
      clear();return null;
    }
    let pads=[];
    try { pads=Array.from(navigator.getGamepads?.()??[]).filter(p=>p?.connected); }
    catch { status('Gamepad unavailable'); }
    if(!panel.hidden){showOptions(pads);return null;}
    if(!chosen && !manual && profile){
      const pad=pads.find(isV5);
      if(pad){
        const binding=saved(pad);
        if(!binding){
          clear();stop();show(true);
          learn={pad:identity(pad),capture:createSetup()};
          chosen=identity(pad);
          showOptions(pads);
          return null;
        }
        change(pad,binding);
      }
    }
    if(!chosen)return null;
    const current=pads.find(p=>identity(p)===chosen);
    if(!current){
      change(null,null);
      status('V5 disconnected');
      return null;
    }
    const next=guard.read(current,map);
    if(!next && sample)stop();
    sample=next;
    status(sample?'V5 connected':'Center sticks',!!sample);
    return sample;
  }
  return {
    poll,clear,
    get reserved(){return !!chosen || !panel.hidden;},
    get sample(){return sample;},
    dispose(){
      window.removeEventListener('gamepaddisconnected',disconnect);
      setup.onclick=$('padKeyboard').onclick=mapButton.onclick=useButton.onclick=list.onchange=null;
      change(null,null);
    }
  };
}
