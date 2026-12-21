import * as THREE from 'three';

// Invert the host's differential-drive integration, using the resolved body
// pose. A blocked robot or an odometry reset shouldn't advance the wheels.
function wheelAngles({frames, config}) {
  const left = new Float64Array(frames.length), right = new Float64Array(frames.length);
  const radius = config.wheelDiameterIn / 2, halfTrack = config.trackWidthIn / 2;
  for (let i = 1; i < frames.length; i++) {
    const a = frames[i - 1], b = frames[i];
    const delta = (b.heading - a.heading) * Math.PI / 180;
    const yaw = Math.atan2(Math.sin(delta), Math.cos(delta));
    const mid = a.heading * Math.PI / 180 + yaw / 2;
    const chord = (b.x - a.x) * Math.sin(mid) + (b.y - a.y) * Math.cos(mid);
    const travel = Math.abs(yaw) < 1e-8 ? chord : chord * yaw / (2 * Math.sin(yaw / 2));
    // Clockwise yaw advances the left side; forward rolling is about -X.
    left[i] = left[i - 1] - (travel + halfTrack * yaw) / radius;
    right[i] = right[i - 1] - (travel - halfTrack * yaw) / radius;
  }
  return {left, right};
}

// Both playback and live driving use these same registered axles. Angles are
// absolute radians from rest so resetting the driver never accumulates error.
export function createWheelRig(root, cad) {
  const wheels = [];
  root.updateWorldMatrix(true, true);
  const toRobot = root.matrixWorld.clone().invert();
  cad.traverse(assembly => {
    if (!assembly.name.startsWith('Wheel_Assembly_')) return;
    const wheel = assembly.children.find(n => n.name.includes('Omni-Directional_Wheel'));
    if (!wheel) return;
    // The imported assembly's origin is NOT the axle. The omni wheel (hub
    // and rollers) and 48T gear each have their own coaxial local origins.
    const gear = assembly.children.find(n => n.name.startsWith('48T_High_Strength_Gear'));
    const parts = [wheel, gear].filter(Boolean).map(node => ({node, rest: node.quaternion.clone()}));
    const localToRobot = new THREE.Matrix4().multiplyMatrices(toRobot, assembly.matrixWorld);
    // CAD side names are reversed after registration. Robot +X is right.
    const x = wheel.position.clone().applyMatrix4(localToRobot).x;
    const axis = new THREE.Vector3(1, 0, 0).transformDirection(localToRobot.invert());
    wheels.push({parts, axis, isLeft: x < 0});
  });
  const spin = new THREE.Quaternion();
  return {
    count: wheels.length,
    setAngles(left, right) {
      for (const {parts, axis, isLeft} of wheels) {
        spin.setFromAxisAngle(axis, isLeft ? left : right);
        for (const {node, rest} of parts) node.quaternion.multiplyQuaternions(spin, rest);
      }
    }
  };
}

export function createWheelPlayback(root, cad, run) {
  if (!run?.frames?.length) return {count: 0, update() {}};
  const wheels = createWheelRig(root, cad), angles = wheelAngles(run);
  return {
    count: wheels.count,
    update(index) { wheels.setAngles(angles.left[index], angles.right[index]); }
  };
}
