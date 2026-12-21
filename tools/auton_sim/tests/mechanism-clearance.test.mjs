import test from 'node:test';
import assert from 'node:assert/strict';
import {Quaternion, Vector3} from 'three';
import {clearanceBoxes} from '../web/mechanism-clearance.mjs';
import {jawPath, jawPoint, mechanismPlayback, rig, toggleMount} from '../web/mechanism-pose.mjs';

const home = {height: 6, lift: 0, gripZ: 5, jawAngle: 0, deployed: 1};
const get = (boxes, id) => boxes.find(b => b.id === id);
const near = (a, b) => assert.ok(Math.abs(a-b) < 1e-9, `${a} != ${b}`);
function covers(boxes, point) {
  return boxes.some(({center, rotation, size}) => {
    const local = new Vector3(...point).sub(new Vector3(...center))
      .applyQuaternion(new Quaternion(...rotation).invert());
    return local.toArray().every((v, i) => Math.abs(v) <= size[i]/2 + 1e-9);
  });
}

test('clearance uses reusable, normalized boxes and deterministic frame-local poses', () => {
  const pose = mechanismPlayback({
    config: {bottomHeightIn: 6, initialClawClosed: true},
    frames: [0, 80, 250].map((t, i) => ({t, height: [4, 15, 30][i], clawClosed: false, togglesDown: true})),
  });
  const first = clearanceBoxes(pose(0));
  const shapes = boxes => boxes.map(({id, category, size}) => ({id, category, size}));
  assert.equal(new Set(first.map(b => b.id)).size, first.length);
  for (const i of [2, 1, 0]) {
    const boxes = clearanceBoxes(Object.freeze(pose(i)));
    assert.deepEqual(shapes(boxes), shapes(first));
    for (const {size, center, rotation} of boxes) {
      assert.ok(size.every(n => Number.isFinite(n) && n > 0));
      assert.ok(center.every(Number.isFinite));
      near(Math.hypot(...rotation), 1);
    }
    if (i === 0) assert.deepEqual(boxes, first);
  }
});

test('lift stages follow reeving; carriage and open U guard track the top, not the grip', () => {
  const a = clearanceBoxes(home);
  const b = clearanceBoxes({...home, height: 30, lift: 24, gripZ: 27});
  for (const side of ['left', 'right']) {
    for (const [holes, delta] of [[34, 0], [30, 8], [28, 16], [22, 24]]) {
      const id = `lift-${side}-${holes}`;
      near(get(b, id).center[2] - get(a, id).center[2], delta);
    }
  }
  assert.ok(covers(b, [0, -4.9, 29.47]));
  assert.ok(covers(b, [0, -5.83, 27]));
  const top = 30 + rig.guideAboveCarriage;
  assert.ok(covers(b, [0, -5.5, top]));
  for (const x of [-3.8, 3.8]) assert.ok(covers(b, [x, -9.5, top]));
  assert.ok(!covers(b, [0, -9, top]));
  assert.ok(!covers(b, [3.8, -9, top+.01]));
});

test('separate jaw plates and rollers follow both pivots without filling the pin throat', () => {
  for (const jawAngle of [0, rig.openAngle/2, rig.openAngle]) {
    const boxes = clearanceBoxes({...home, jawAngle});
    for (const z of [home.gripZ, home.gripZ-.89, home.gripZ+.89, home.gripZ+2.6]) {
      assert.ok(!covers(boxes, [0, rig.gripY, z]));
    }
    for (const side of [-1, 1]) {
      const points = jawPath.map(p => jawPoint(side, jawAngle, p));
      assert.ok(covers(boxes, [...points.at(-1), home.gripZ]));
      assert.ok(covers(boxes, [...points[2], home.gripZ+2.6]));
      for (const point of points) {
        for (const dz of [-.89, .89]) assert.ok(covers(boxes, [...point, home.gripZ+dz]));
      }
    }
  }
  const open = clearanceBoxes({...home, jawAngle: rig.openAngle});
  assert.ok(!covers(open, [...jawPoint(1, 0, jawPath.at(-1)), home.gripZ]));
});

test('toggle links, tie and tips pitch around the front hinge, leaving a gap between tips', () => {
  const fixed=clearanceBoxes(home);
  for (const deployed of [0, .5, 1]) {
    const boxes = clearanceBoxes({...home, deployed});
    const fromPivot = (x, y, z) => new Vector3(x, y, z)
      .applyAxisAngle(new Vector3(1, 0, 0), (72-67*deployed)*Math.PI/180)
      .add(new Vector3(0, 6.55, 12.65)).toArray();
    for(const id of ['toggle-crossbar','toggle-left-rail','toggle-right-rail','toggle-left-joint','toggle-right-joint']){
      assert.deepEqual(get(boxes,id),get(fixed,id));
    }
    for (const side of [-1, 1]) {
      const tip = get(boxes, side < 0 ? 'toggle-left-roller' : 'toggle-right-roller');
      fromPivot(side*6.91, 5.2, .2).forEach((v, i) => near(tip.center[i], v));
      assert.ok(covers(boxes, fromPivot(side*5.63, (1.55+3.62)/2, .55)));
      assert.ok(covers(boxes, fromPivot(side*6.91, 5.2, -.2)));
    }
    assert.ok(covers(boxes, fromPivot(0, toggleMount.tieY, .55)));
    assert.ok(!covers(boxes, fromPivot(0, 5.2, .2)));
  }
});
