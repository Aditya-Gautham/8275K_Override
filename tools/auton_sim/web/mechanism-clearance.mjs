import {jawPath, jawPoint, rails, rig, toggleMount, togglePath, togglePitch, supportZ, cascadeMount} from './mechanism-pose.mjs';


// Approximate occupied material for read-only clearance queries. All dimensions
// are inches in robot space. Only transforms change, so a preview can reuse its
// boxes by index when scrubbing, including through a partial stroke.
export function clearanceBoxes({height, lift, gripZ, jawAngle, deployed}) {
  const boxes = [];
  function box(id, category, center, size, rotation = [0, 0, 0, 1]) {
    boxes.push({id, category, center, size, rotation});
  }

  box('carriage-bridge', 'Carriage', [0, -4.9, height - .53], [7.5, .8, 1]);
  box('claw-motor', 'Claw', [0, -5.83, gripZ], [4.6, 1.26, 1.88]);
  const guideZ = height + rig.guideAboveCarriage - .045;
  box('guard-back', 'Guard', [0, -5.575, guideZ], [8.6, 1.35, .09]);
  for (const side of [-1, 1]) {
    const hand = side < 0 ? 'left' : 'right';
    for (const {holes, y, low, high, fraction} of rails) {
      box(`lift-${hand}-${holes}`, 'Lift', [side * rig.railX, y, (low + high)/2 + fraction * lift],
        [.55, 1, high - low]);
    }
    box(`guard-${hand}`, 'Guard', [side * 3.8, -7.875, guideZ], [1, 3.25, .09]);

    // Separate upper and lower plates preserve both the throat and the gaps
    // between rollers. Compute link lengths in the undeformed jaw frame.
    const points = jawPath.map(p => jawPoint(side, jawAngle, p));
    for (let i = 1; i < points.length; i++) {
      const [x0, y0] = points[i-1], [x1, y1] = points[i];
      const [u, v] = jawPath[i], [u0, v0] = jawPath[i-1];
      const length = Math.hypot(u - u0, v - v0);
      const half = Math.atan2(y1 - y0, x1 - x0)/2;
      for (const plate of [-1, 1]) {
        box(`jaw-${hand}-${i}-${plate < 0 ? 'lower' : 'upper'}`, 'Claw',
          [(x0 + x1)/2, (y0 + y1)/2, gripZ + plate * .89], [length, .4, .105],
          [0, 0, Math.sin(half), Math.cos(half)]);
      }
    }
    for (const i of [1, 4, points.length - 1]) {
      box(`jaw-${hand}-roller-${i}`, 'Claw', [...points[i], gripZ], [.4, .4, 1.8]);
    }
    box(`jaw-${hand}-axle`, 'Claw', [...points[2], gripZ + .85], [.2, .2, 3.5]);
    box(`jaw-${hand}-wheel`, 'Claw', [...points[2], gripZ + 2.6], [1.76, 1.76, .15]);
  }
  // Map arm-local centers and orientations through the same X hinge as the
  // renderer. A guide's local Z turn must be applied before the hinge pitch.
  const {footY,footZ,hingeY,hingeZ,tieY,tieZ,x}=toggleMount;
  const pitch = togglePitch(deployed);
  const c = Math.cos(pitch), s = Math.sin(pitch), cx = Math.cos(pitch/2), sx = Math.sin(pitch/2);
  function toggle(id, x, y, z, size, angle = 0) {
    const cz = Math.cos(angle/2), sz = Math.sin(angle/2);
    box(`toggle-${id}`, 'Toggle', [x, hingeY + c*y - s*z, hingeZ + s*y + c*z],
      size, [sx*cz, -sx*sz, cx*sz, cx*cz]);
  }
  const crossY=hingeY-1.05,dy=hingeY-footY,dz=hingeZ-footZ;
  const railHalfAngle=Math.atan2(dz,dy)/2;
  box('toggle-crossbar','Toggle',[0,crossY,supportZ(crossY)],[2*x,.182,.182]);
  toggle('tie', 0, tieY, tieZ, [2*togglePath[2][0]+.12, .23, .23]);
  for (const side of [-1, 1]) {
    const hand = side < 0 ? 'left' : 'right';
    // The long angle and the bearing do not move with the shafts.
    box('toggle-'+hand+'-rail','Toggle',[side*x,(footY+hingeY)/2,(footZ+hingeZ)/2],
      [.48,Math.hypot(dy,dz)+.5,.48],[Math.sin(railHalfAngle),0,0,Math.cos(railHalfAngle)]);
    box('toggle-'+hand+'-joint','Toggle',[side*x,hingeY,hingeZ],[.8,.68,.58]);
    for(const level of ['lower','upper']){
      const z=cascadeMount[level+'Z'];
      box('motor-'+hand+'-'+level,'Cascade motor',[side*5.8,cascadeMount.y,z],[2.76,2.74,1.31]);
    }
    for (let i = 1; i < togglePath.length; i++) {
      const [x0, y0] = togglePath[i-1], [x1, y1] = togglePath[i];
      const dx = side * (x1 - x0), dy = y1 - y0;
      toggle(`${hand}-link-${i}`, side*(x0+x1)/2, (y0+y1)/2, tieZ,
        [Math.hypot(dx, dy), .226, .177], Math.atan2(dy, dx));
    }
    toggle(`${hand}-roller`, side*togglePath.at(-1)[0], togglePath.at(-1)[1], .2, [.444, .444, .84]);
  }
  return boxes;
}
