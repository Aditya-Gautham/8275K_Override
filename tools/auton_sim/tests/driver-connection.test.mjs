import test from 'node:test';
import assert from 'node:assert/strict';
import {connectDriverPad} from '../web/driver-connection.mjs';

// Browser boundary only: keep the real discovery, guided mapping, saved-profile
// lookup, input conversion, and neutral gate in the test.
function browser(t) {
  const devices = [], saved = new Map(), win = new EventTarget();
  const elements = Object.fromEntries([
    'padPanel','padList','padSetup','padPrompt','padMap','padUse','padStep',
    'padKeyboard','padLabel','driverSource','driverHint',
  ].map(id => [id, {dataset:{},setAttribute(name,value){this[name]=value;}}]));
  elements.padPanel.hidden = true;
  elements.driverHint.textContent = 'Keyboard help';
  elements.padList.replaceChildren = function(...options) {
    this.value = options[0]?.value ?? '';
  };
  const cap = {textContent:'C'};
  const close = {title:'Close claw',dataset:{key:'KeyC'},querySelector:()=>cap};
  const doc = {hidden:false,hasFocus:()=>true,getElementById:id=>elements[id],querySelectorAll:()=>[close]};
  const mocks = {
    window:win, document:doc, navigator:{getGamepads:()=>devices},
    localStorage:{getItem:key=>saved.get(key)??null,setItem:(key,value)=>saved.set(key,value)},
    Option:class {constructor(text,value){this.text=text;this.value=value;}},
  };
  for (const [name,value] of Object.entries(mocks)) {
    const descriptor = Object.getOwnPropertyDescriptor(globalThis,name);
    Object.defineProperty(globalThis,name,{configurable:true,value});
    t.after(()=>{
      if (descriptor) Object.defineProperty(globalThis,name,descriptor);
      else delete globalThis[name];
    });
  }
  return {devices,saved,win,doc,close,cap,...elements};
}

test('Driver discovers a V5, learns controls, stops on unplug and rearms a saved map only from neutral',t=>{
  const ui = browser(t);
  let stops = 0;
  const connect = ()=>connectDriverPad({profile:{},stop(){stops++;},invalidate(){}});
  let link = connect();
  const v5 = {id:'VEX Robotics V5 Controller (Vendor: 2888 Product: 0503)',index:2,
    connected:true,mapping:'',axes:[0,0,0,0,3.28],buttons:Array.from({length:16},()=>({pressed:false}))};
  ui.devices.push({...v5,id:'Unrelated gamepad',index:0},null);
  assert.equal(link.poll(),null);
  assert.equal(link.reserved,false);

  // A gesture exposes the gamepad to the browser. Don't map that gesture.
  v5.buttons[0].pressed=true;
  ui.devices.push(v5);
  assert.equal(link.poll(),null);
  assert.equal(link.reserved,true);
  assert.equal(ui.padPanel.hidden,false);
  assert.match(ui.padPrompt.textContent,/release/i);
  v5.buttons[0].pressed=false;
  link.poll();
  // Deliberately non-standard axis order, orientation, and button numbers.
  const gestures = [
    [/left stick/i, down=>v5.axes[3]=down ? -.9 : 0],
    [/right stick/i, down=>v5.axes[0]=down ? .8 : 0],
    ...[[/L1/,9],[/L2/,8],[/Press B/,2],[/R1/,3],[/R2/,12]].map(([name,index])=>
      [name,down=>v5.buttons[index].pressed=down]),
  ];
  for (const [prompt,move] of gestures) {
    assert.match(ui.padPrompt.textContent,prompt);
    move(true);
    assert.equal(link.poll(),null);
    assert.equal(ui.saved.size,0);
    move(false);
    assert.equal(link.poll(),null);
  }
  assert.equal(ui.saved.size,1);
  assert.equal(ui.padPanel.hidden,true);
  assert.equal(ui.driverSource.textContent,'V5 controller');
  assert.equal(ui.cap.textContent,'R1');
  assert.equal(ui.close.disabled,true);
  assert.equal(link.poll().pad,true);
  assert.equal(ui.padSetup.dataset.ready,'true');
  v5.axes[3]=-.75;
  v5.axes[0]=-.25;
  v5.buttons[9].pressed=v5.buttons[3].pressed=true;
  assert.deepEqual(link.poll(),{pad:true,throttle:.75,turn:-.25,raise:true,lower:false,
    home:false,r1:true,r2:false});
  const beforeUnplug=stops;
  ui.devices[2]=null;
  ui.win.dispatchEvent(Object.assign(new Event('gamepaddisconnected'),{gamepad:v5}));
  assert.equal(stops,beforeUnplug+1);
  assert.equal(link.sample,null);
  assert.equal(link.reserved,false);
  assert.equal(ui.driverSource.textContent,'Keyboard');
  assert.equal(ui.close.disabled,false);
  assert.equal(ui.cap.textContent,'C');
  assert.equal(link.poll(),null);
  link.dispose();

  // Re-enter Driver with the same device at a different index and held inputs.
  ui.devices[1]={...v5,index:1};
  link=connect();
  assert.equal(link.poll(),null);
  assert.equal(link.reserved,true);
  assert.equal(ui.padPanel.hidden,true);
  assert.equal(ui.padSetup.dataset.ready,'false');
  v5.axes[3]=v5.axes[0]=0;
  assert.equal(link.poll(),null);
  v5.buttons[9].pressed=v5.buttons[3].pressed=false;
  assert.equal(link.poll().pad,true);
  v5.buttons[12].pressed=true;
  assert.equal(link.poll().r2,true);
  ui.doc.hidden=true;
  assert.equal(link.poll(),null);
  ui.doc.hidden=false;
  assert.equal(link.poll(),null);
  v5.buttons[12].pressed=false;
  assert.equal(link.poll().pad,true);
  const beforeMissing=stops;
  ui.devices[1]=null; // Also recover if a browser drops the disconnect event.
  assert.equal(link.poll(),null);
  assert.equal(stops,beforeMissing+1);
  assert.equal(link.reserved,false);
  link.dispose();
});
