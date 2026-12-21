import * as THREE from 'three';
import {cascadeMount, toggleMount, togglePitch, togglePath, supportZ} from './mechanism-pose.mjs';
import {RoundedBoxGeometry} from 'three/addons/geometries/RoundedBoxGeometry.js';
import {mergeGeometries} from 'three/addons/utils/BufferGeometryUtils.js';

// Robot-local inches: +Y is the Brain/tank end, +Z up. The GLB supplies the
// mounting frame; the newer hardware is scaled from the photos' 1/2" hole pitch.
// The pivot travel and rod stroke are illustrative, not measured linkage limits.
const {footY, footZ, hingeY, hingeZ, tieY, tieZ, ramY} = toggleMount;
const frameY=toggleMount.postY, frameZ=supportZ(frameY), ramZ=supportZ(ramY)+.8;
const silver = 0xc8cbd0, satin = 0x999fa6, bright = 0xe4e3dd, white = 0xeae7d9;
const dark = 0x202329, rubber = 0x12151a, graphite = 0x363a40, recess = 0x0c1016;
const red = 0xc6291c, yAxis = new THREE.Vector3(0, 1, 0);

// Combine all details of each rigid assembly into one draw call. Only the piston
// rod changes length. No mesh or geometry allocations during playback.
function fabrication(parent, name) {
  const parts = [];
  function add(geometry, shade, x, y, z) {
    const g = geometry.index ? geometry.toNonIndexed() : geometry;
    g.deleteAttribute('uv');
    g.translate(x, y, z);
    const c = new THREE.Color(shade);
    const colors = new THREE.BufferAttribute(new Float32Array(3 * g.attributes.position.count), 3);
    for (let i = 0; i < colors.count; ++i) colors.setXYZ(i, c.r, c.g, c.b);
    g.setAttribute('color', colors);
    parts.push(g);
  }
  function box(color, x, y, z, w, d, h, bevel = 0) {
    const geometry = bevel ? new RoundedBoxGeometry(w, d, h, 1, bevel) : new THREE.BoxGeometry(w, d, h);
    add(geometry, color, x, y, z);
  }
  function cylinder(color, x, y, z, radius, length, axis = 'z', segments = 12) {
    const g = new THREE.CylinderGeometry(radius, radius, length, segments);
    if (axis === 'x') g.rotateZ(Math.PI / 2);
    if (axis === 'z') g.rotateX(Math.PI / 2);
    add(g, color, x, y, z);
  }
  // Flat, bent bar in the XY plane; round the joints and end radii.
  function link(color, z, width, height, points) {
    for (let i = 0; i < points.length; i++) {
      const [x, y] = points[i];
      cylinder(color, x, y, z, width / 2, height);
      if (!i) continue;
      const [a, b] = points[i - 1];
      const span = new THREE.BoxGeometry(Math.hypot(x - a, y - b), width, height);
      span.rotateZ(Math.atan2(y - b, x - a));
      add(span, color, (a + x) / 2, (b + y) / 2, z);
    }
  }
  // Real through-holes, rather than painted squares that float above a strip.
  function strip(x, y, z, holes, axis = 'x') {
    const half = holes * .25;
    const shape = new THREE.Shape();
    shape.moveTo(-half, -.24).lineTo(half, -.24).lineTo(half, .24).lineTo(-half, .24).closePath();
    for (let i = 0; i < holes; ++i) {
      const c = -half + .25 + i * .5, h = .094;
      const hole = new THREE.Path();
      hole.moveTo(c - h, -h).lineTo(c - h, h).lineTo(c + h, h).lineTo(c + h, -h).closePath();
      shape.holes.push(hole);
    }
    const g = new THREE.ExtrudeGeometry(shape, {depth: .07, bevelEnabled: false});
    g.translate(0, 0, -.035);
    if (axis === 'y') g.rotateZ(Math.PI / 2);
    if (axis === 'z') g.rotateY(-Math.PI / 2).rotateZ(Math.PI / 2);
    if (axis === 'face') g.rotateX(Math.PI / 2);
    add(g, silver, x, y, z);
  }
  function finish() {
    const mesh = new THREE.Mesh(mergeGeometries(parts), new THREE.MeshStandardMaterial({
      vertexColors: true, metalness: .27, roughness: .47,
    }));
    mesh.name = name;
    parent.add(mesh);
    return mesh;
  }
  return {box, cylinder, link, strip, finish};
}

function hideSupersededParts(cad) {
  // Exact part names / instance suffixes in the retained export. In particular
  // the drive motors, drive wheels, other shafts and rear aligner stay registered.
  const replaced = new Set([
    'PneumaticReservoir(276-8749)', '1x2x1x16AluminumC-Channel(276-2289)',
    '85"HighStrengthShaft(276-7465)', '1x1x10AluminumAngle(276-6484)',
    '1x1x10AluminumAngle(276-6484)1', 'V5SmartMotor(55W)(276-4842)',
    'V5SmartMotor(55W)(276-4842)1', '8TSprocket,6P(276-8030)2', '8TSprocket,6P(276-8030)4',
    'HighStrengthPillowBlockBearing(276-8383)2', 'HighStrengthPillowBlockBearing(276-8383)3',
  ]);
  cad.traverse(node => {
    const name = node.name.replace(/[\s_\u200e\u200f]/g, '');
    // Retire the old roller supports and two-piece angled arms. The current
    // robot has uninterrupted 1x1s, fabricated below from the new endpoints.
    if (/^1x1x(?:15|16|26)AluminumAngle\(276-6484\)1?$/.test(name)) node.visible=false;
    if (replaced.has(name) || /^2"30AStraightFlexWheel\(217-6353\)[123]?$/.test(name)) node.visible = false;
  });
}

// Move only the original cascade gear train. Drivetrain assemblies contain
// similarly named gears and must remain at their original wheel axles.
function lowerTransmission(cad) {
  const matching = /^(?:24TSprocket,6P\(276-8329\)|24THighStrengthSprocket\(276-3879\)|16TSprocket,6P\(276-8328\)|36TGear\(276-2169-002\)|36THighStrengthGear\(276-7747\)|#8-32x1-34"StarDriveScrew\(33-40\))1?$/;
  for(const node of cad.getObjectByName('Chassis_Copy_1')?.children??[]){
    const name=node.name.replace(/[\s_\u200e\u200f]/g,'');
    if(matching.test(name)||name==='115"StandardShaft(276-1149)'){
      node.position.y-=.0254*cascadeMount.drop;
      node.position.x+=.0254*cascadeMount.shiftY;
    }
  }
}

function electronics(s) {
  // Brain: raised screen bezel with inset glass, home key and two banks of RJ ports.
  s.box(graphite, 0, 3.040, 5.93, 6.24, 1.46, 4.14, .26);
  s.box(0x626769, 0, 3.680, 5.94, 6.05, .45, 3.49, .17);
  s.box(recess, -.37, 3.918, 5.92, 4.4, .075, 2.7, .035);
  s.box(0x202932, -.37, 3.962, 5.92, 4.26, .025, 2.55);
  s.box(rubber, 2.32, 3.932, 5.94, .62, .11, .65, .054);
  s.cylinder(silver, 2.32, 3.993, 5.94, .17, .023, 'y', 20);
  s.cylinder(dark, 2.32, 4.008, 5.94, .13, .022, 'y', 20);
  s.box(bright, 2.32, 4.028, 6.085, .042, .02, .18);
  for (const z of [4.145, 7.75]) {
    for (let j = 0; j < 10; ++j) {
      const x = (j - 4.5) * .47;
      s.box(rubber, x, 3.762, z, .398, .125, .289);
      s.box(recess, x, 3.831, z, .312, .024, .198);
      s.box(satin, x, 3.847, z - .068, .16, .015, .027);
    }
  }
  s.box(dark, 0, 2.860, 3.235, 6.73, 2.3, 1.16, .15);
  s.box(graphite, -2.6, 2.860, 3.235, 1.45, 2.34, 1.2, .11);
  s.strip(0, 2.870, 2.632, 17);
  for(const z of [8.23,frameZ-.35])s.cylinder(dark,0,frameY,z,.09,8.74,'x');

  // Relocated aluminum air reservoir, plastic end caps, straps, corner skids.
  s.cylinder(silver, 0, 5.35, 1.72, .838, 7.32, 'x', 36);
  s.strip(0, 5.98, 2.41, 23);
  for (const side of [-1, 1]) {
    s.cylinder(white, 3.83 * side, 5.35, 1.72, .85, .45, 'x', 32);
    s.cylinder(satin, 4.12 * side, 5.35, 1.72, .27, .2, 'x');
    s.cylinder(rubber, 3.32 * side, 5.35, 1.72, .86, .11, 'x', 32);
    s.box(dark, 3.32 * side, 5.84, 2.46, .12, .78, .16);
    for (const z of [.46, 1.85]) {
      s.link(dark, z, .26, .22, [[4.36 * side, 5.07], [4.36 * side, 5.92],
        [5.56 * side, 6.29], [6.72 * side, 5.91], [6.72 * side, 5.32]]);
    }
    for (const x of [4.36, 6.72]) s.cylinder(dark, x * side, 5.9, 1.33, .135, 1.97);
    const midZ=frameZ-3.55;
    s.strip(4.33 * side, frameY, midZ, 15, 'z');
    s.box(satin, 4.12 * side, frameY-.22, midZ, .065, .52, 7.5);
    for (const z of [4.96, 7.46]) {
      s.box(dark, 3.61 * side, frameY+.1, z, 1.2, .23, .28);
      s.cylinder(satin, 3.61 * side, frameY+.245, z, .091, .07, 'y', 8);
    }
    for (const z of [2.46, 4.96, 7.96, frameZ]) {
      s.cylinder(bright, 4.33 * side, frameY+.08, z, .127, .109, 'y', 8);
    }
    // Two stacked, outward-facing motor housings with inset caps and ribs.
    const y=cascadeMount.y;
    for (const z of [cascadeMount.lowerZ,cascadeMount.upperZ]) {
      s.box(dark, 5.76 * side, y, z, 2.68, 2.74, 1.31, .156);
      s.box(graphite, 7.09 * side, y, z, .145, 2.53, 1.15, .07);
      s.box(0x292b2f, 7.17 * side, y, z, .025, 2.32, .953);
      for (let j = 0; j < 9; ++j) s.box(recess, 5.83 * side, y-.64 + j * .155, z + .656, 1.14, .071, .016);
      s.cylinder(satin, 4.37 * side, y, z, .42, .3, 'x');
    }
  }
}

function toggleAssembly(frame, s, arm) {
  // One continuous 1x1 diagonal on each side, rigid from the chassis to
  // the two shaft bearings. Its holes and return flange share one slope.
  const dy=hingeY-footY,dz=hingeZ-footZ,span=Math.hypot(dy,dz);
  const slope = new THREE.Group();
  slope.name='Fixed toggle diagonals';
  slope.position.set(0,(footY+hingeY)/2,(footZ+hingeZ)/2);
  slope.rotation.x=Math.atan2(dz,dy);
  frame.add(slope);
  const rail=fabrication(slope,'Fixed 1x1 angle pair');
  s.strip(0,frameY,frameZ-.04,18);
  s.strip(0,frameY-.21,frameZ-.25,18,'face');
  s.cylinder(dark,0,ramY,ramZ,.096,8.85,'x');
  s.box(graphite,0,ramY,ramZ,.5,.52,.48,.06);
  const crossY=hingeY-1.05;
  s.cylinder(dark,0,crossY,supportZ(crossY),.091,2*toggleMount.x,'x');
  for(const side of [-1,1]){
    const x=toggleMount.x*side;
    rail.strip(x,0,0,Math.round(span*2)+1,'y');
    rail.box(silver,x-side*.21,0,-.2,.065,span+.38,.44);
    for(const y of [footY,frameY,hingeY]){
      s.cylinder(satin,x,y,supportZ(y),.14,.67,'x',12);
      s.cylinder(bright,x+side*.355,y,supportZ(y),.096,.07,'x',6);
    }
    s.box(graphite,x,ramY,ramZ-.4,.35,.42,1,.076);
    s.box(graphite,x,hingeY,hingeZ,.67,.68,.58,.08);
    s.cylinder(dark,x,hingeY,hingeZ,.19,.8,'x');
    s.cylinder(silver,x+.42*side,hingeY,hingeZ,.112,.075,'x',8);

    // Only the short bent shafts, their roller ends and tie rod flap.
    arm.cylinder(satin,x,0,tieZ/2,.125,tieZ);
    arm.link(bright,tieZ,.226,.177,togglePath.map(([px,py])=>[px*side,py]));
    const tieX=togglePath[2][0]*side;
    arm.cylinder(dark,tieX,tieY,tieZ,.227,.29);
    arm.cylinder(silver,tieX,tieY,tieZ+.183,.113,.075,'z',8);
    const [tx,ty]=togglePath.at(-1);
    arm.cylinder(satin,side*tx,ty,.16,.089,.82);
    arm.cylinder(white,side*tx,ty,.202,.146,.42);
    arm.cylinder(rubber,side*tx,ty,-.067,.222,.29,'z',20);
    arm.cylinder(satin,side*tx,ty,.681,.117,.092,'z',8);
  }
  rail.finish();
  arm.cylinder(dark,0,tieY,tieZ,.115,2*togglePath[2][0]+.12,'x');
  arm.cylinder(white,0,tieY,tieZ,.194,.77,'x');
  arm.box(white,0,tieY,tieZ,.366,.386,.369,.059);
}

export function createFrontHardware(root, cad) {
  hideSupersededParts(cad);
  lowerTransmission(cad);
  const frame = new THREE.Group();
  frame.name = 'Front hardware';
  root.add(frame);
  const arms = new THREE.Group();
  arms.name = 'Toggle pivot';
  arms.position.set(0, hingeY, hingeZ);
  frame.add(arms);
  const fixed = fabrication(frame, 'Brain, reservoir, stacked motors and toggle mount');
  const moving = fabrication(arms, 'Toggle tie bar and bent shafts');
  electronics(fixed);
  toggleAssembly(frame, fixed, moving);
  fixed.finish();
  moving.finish();

  const ram = new THREE.Group();
  ram.name = 'Toggle actuator';
  ram.position.set(0, ramY, ramZ);
  frame.add(ram);
  const sleeve = fabrication(ram, 'Red air cylinder');
  sleeve.cylinder(satin, 0, .51, 0, .212, .89, 'y', 20);
  sleeve.cylinder(red, 0, 2.27, 0, .251, 2.86, 'y', 24);
  sleeve.cylinder(bright, 0, .873, 0, .259, .13, 'y', 20);
  sleeve.cylinder(white, 0, 3.86, 0, .258, .37, 'y', 20);
  sleeve.cylinder(satin, 0, 4.14, 0, .153, .21, 'y', 16);
  sleeve.finish();
  const rod = fabrication(ram, 'Telescoping piston rod');
  rod.cylinder(bright, 0, .5, 0, .076, 1, 'y', 16);
  const shaft = rod.finish();
  shaft.position.y = 4.2;
  const delta = new THREE.Vector3();
  let last;
  function update(deployedFraction) {
    const t = Number.isFinite(deployedFraction) ? THREE.MathUtils.clamp(deployedFraction, 0, 1) : 0;
    if (last === t) return;
    last = t;
    arms.rotation.x = togglePitch(t);
    // Solve against the moving tie rod in local coordinates, not world space:
    // robot heading and scrubbing through playback cannot change the rod stroke.
    delta.set(0, tieY, tieZ).applyQuaternion(arms.quaternion).add(arms.position).sub(ram.position);
    shaft.scale.y = Math.max(0, delta.length() - shaft.position.y);
    ram.quaternion.setFromUnitVectors(yAxis, delta.normalize());
  }
  update(0);
  return {update};
}
