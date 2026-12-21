// HID input only. Never open a serial port or send data to a controller.
// Chrome exposes the V5 as a non-standard gamepad. Learn its axis order,
// signs and buttons on this computer rather than assuming an Xbox layout.
export function isV5(pad) {
  return /\bV5\s*(?:controller|game\s*pad)\b|\b2888\b.*\b0?503\b/i.test(pad.id);
}
export const setupSteps = [
  ['throttle','Push the left stick up'],
  ['turn','Push the right stick right'],
  ['raise','Press L1 to raise the lift'],
  ['lower','Press L2 to lower the lift'],
  ['home','Press B to return home'],
  ['r1','Press R1 to close the claw'],
  ['r2','Press R2 to open the claw'],
];
export const profileKey = p => JSON.stringify(['8275k.pad.v1',p.id,p.mapping,p.axes.length,p.buttons.length]);
const pressed = b => !!b?.pressed || b?.value > .5;
const released = pad => !pad.buttons.some(pressed);
const centered = v => Number.isFinite(v) && Math.abs(v) <= 10/127;

export function validMapping(pad, map) {
  if (!map || !pad) return false;
  const axes = [map.throttle,map.turn];
  const buttons = setupSteps.slice(2).map(([key])=>map[key]);
  return axes.every(a=>Number.isInteger(a?.index) && a.index>=0 && a.index<pad.axes.length &&
      (a.sign===1 || a.sign===-1)) && axes[0].index!==axes[1].index &&
    new Set(buttons).size===buttons.length &&
    buttons.every(i=>Number.isInteger(i) && i>=0 && i<pad.buttons.length);
}

export function createSetup() {
  const map = {};
  let step=0, wait=true, axes;
  return function sample(pad) {
    if (!axes) {
      // An extra HID hat can rest outside [-1,1]. Ignore it, not the sticks.
      const candidates = pad.axes.map((v,i)=>centered(v)?i:-1).filter(i=>i>=0);
      if (!released(pad) || candidates.length<4) return {step,prompt:'Center both sticks and release all buttons'};
      axes=candidates;
    }
    const active = axes.filter(i=>!centered(pad.axes[i]));
    if (wait) {
      if (active.length || !released(pad)) return {step,prompt:'Release and center the controls'};
      wait=false;
    }
    if (step===setupSteps.length) return {step,map};
    const [key,prompt]=setupSteps[step];
    if (step<2) {
      if (!released(pad) || active.length!==1 || !(Math.abs(pad.axes[active[0]])>.65)) return {step,prompt};
      const index=active[0];
      if (map.throttle?.index===index) return {step,prompt:'Use the other stick · right stick right'};
      map[key]={index,sign:Math.sign(pad.axes[index])};
    } else {
      const buttons=pad.buttons.map((b,i)=>pressed(b)?i:-1).filter(i=>i>=0);
      if (active.length || buttons.length!==1) return {step,prompt};
      if (Object.values(map).includes(buttons[0])) return {step,prompt:'Already mapped · '+prompt};
      map[key]=buttons[0];
    }
    step++;
    wait=true;
    return {step,prompt:'Release and center the controls'};
  };
}

export function readPad(pad,map) {
  if (!pad?.connected || !validMapping(pad,map)) return null;
  const axis = a => pad.axes[a.index]*a.sign;
  const throttle=axis(map.throttle), turn=axis(map.turn);
  if (![throttle,turn].every(v=>Number.isFinite(v)&&Math.abs(v)<=1.01)) return null;
  const input={pad:true,throttle,turn};
  for (const [key] of setupSteps.slice(2)) input[key]=pressed(pad.buttons[map[key]]);
  return input;
}

// A disconnect, Stop, hidden window or lost focus disarms the sticks and
// buttons as well as clearing the simulator's local command latches.
export function neutralGate() {
  let ready=false;
  return {
    reset(){ready=false;},
    read(pad,map) {
      const input=readPad(pad,map);
      if (!input) {ready=false;return null;}
      if (!ready) ready=centered(input.throttle)&&centered(input.turn)&&released(pad);
      return ready?input:null;
    }
  };
}
