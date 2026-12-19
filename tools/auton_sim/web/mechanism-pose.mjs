// Robot space: inches, +X right, +Y toward the Brain, +Z up.
// Chassis Copy 1 supplies the rail lengths; the three-stage reeving, jaw and
// pneumatic travel are visual estimates, not measured actuator response.
export const rig = Object.freeze({
  railX:3.464, shaftX:2.55, jawPivotX:1.48, jawPivotY:-6.46, gripY:-9,
  openAngle:26*Math.PI/180, jawMs:145, toggleMs:230, guideAboveCarriage:8.45,
});
// Estimated mount: at a 6 in carriage bottom the jaw center straddles the
// flange of a standing 6.5 in pin. An explicit calibration (including 0) wins.
export const defaultGripOffsetZ = 6.5 / 2 - 6;
export function gripHeight(carriageHeight, settings) {
  return carriageHeight + (settings?.gripOffsetZ ?? defaultGripOffsetZ);
}
// Side-profile landmarks, in inches. The two supports are a single rigid
// slope from the chassis to the shaft bearings; only the distal bent shafts
// flap. The drop and endpoint angles are estimates from the December photos.
const motorY=.5, motorDrop=2.75;
export const cascadeMount = Object.freeze({
  y:motorY, shiftY:motorY-1.17, drop:motorDrop,
  lowerZ:6.35-motorDrop, upperZ:7.81-motorDrop,
});
export const toggleMount = Object.freeze({
  footY:-4.1, footZ:3.75, hingeY:6.55, hingeZ:12.65, x:4.37, postY:2.25,
  stowed:72*Math.PI/180, deployed:5*Math.PI/180,
  tieY:1.55, tieZ:.55, ramY:.6,
});
export const togglePath = [[4.37,0],[4.37,.93],[4.62,1.55],[6.64,3.62],[6.91,4.12],[6.91,5.2]];
export function supportZ(y) {
  const {footY,footZ,hingeY,hingeZ}=toggleMount;
  return footZ+(y-footY)*(hingeZ-footZ)/(hingeY-footY);
}
export function togglePitch(deployed) {
  const t=Math.min(1,Math.max(0,deployed));
  return (1-t)*toggleMount.stowed+t*toggleMount.deployed;
}

export const rails = [
  {holes:34,y:-1.25,low:.626,high:17.626,fraction:0},
  {holes:30,y:-2.25,low:2.626,high:17.626,fraction:1/3},
  {holes:28,y:-3.25,low:3.626,high:17.626,fraction:2/3},
  {holes:22,y:-4.25,low:3.626,high:14.626,fraction:1},
];

// Resolve commands on the recorded clock, not the renderer's frame rate. A
// reversal partway through a stroke starts at the current position. Repeated
// identical commands do not restart the stroke. Seeking never mutates a run.
function stroke(frames, key, initial, duration) {
  const out = new Float32Array(frames.length);
  let target = Number(initial), from = target, start = frames[0].t;
  for (let i=0;i<frames.length;i++) {
    const f=frames[i], q=Math.min(1, Math.max(0,(f.t-start)/duration));
    const value=from+(target-from)*q*q*(3-2*q);
    out[i]=value;
    if (f[key]!=null && Number(f[key])!==target) {
      from=value; target=Number(f[key]); start=f.t;
    }
  }
  return out;
}

export function mechanismPlayback({frames,config,settings}) {
  const closed=stroke(frames,'clawClosed',config.initialClawClosed??frames[0].clawClosed,rig.jawMs);
  const deployed=stroke(frames,'togglesDown',false,rig.toggleMs);
  return i=>{
    const f=frames[i], height=Math.max(config.bottomHeightIn, f.height);
    return {
      height, lift:height-config.bottomHeightIn, gripZ:f.grip?.[2]??gripHeight(height,settings),
      jawAngle:(1-closed[i])*rig.openAngle, deployed:deployed[i],
    };
  };
}

// Shared pivots and tangent segments for the fingers and clearance envelopes.
// The notch around the pin is deliberately open, not one box across both tips.
export const jawPath = [[0,0],[.55,-.74],[.68,-1.75],[.49,-2.93],[.05,-3.7],[-.58,-4.07]];
export function jawPoint(side, angle, [x,y]) {
  const c=Math.cos(angle), s=Math.sin(angle);
  return [side*(rig.jawPivotX+x*c-y*s),rig.jawPivotY+x*s+y*c];
}
