import test from 'node:test';
import assert from 'node:assert/strict';
import {readFile} from 'node:fs/promises';
import * as THREE from 'three';
import {GLTFLoader} from 'three/addons/loaders/GLTFLoader.js';
import {createWheelPlayback} from '../web/wheel-playback.mjs';

const radius = 1.375, halfTrack = 5.375;
const config = {wheelDiameterIn: 2 * radius, trackWidthIn: 2 * halfTrack};
const pose = (x, y, heading = 0) => ({x, y, heading});
const asset = name => readFile(new URL('../web/assets/' + name, import.meta.url));

test('registered GLB rolls all six wheel hubs, rollers and driven gears without moving other meshes', async () => {
  const bytes = await asset('robot.glb');
  const {scene: cad} = await new GLTFLoader().parseAsync(
    bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength), '');
  const {originCadIn: [x, y, z]} = JSON.parse(await asset('robot-collision.json'));
  const root = new THREE.Group(), registration = new THREE.Group();
  cad.rotation.x = Math.PI / 2;
  cad.scale.setScalar(1 / .0254);
  registration.rotation.z = Math.PI / 2;
  registration.position.set(y, -x, -z);
  root.add(registration);
  registration.add(cad);
  root.updateMatrixWorld(true);

  const rotating = new Map(), rest = new Map();
  cad.traverse(n => {
    if (n.isMesh) rest.set(n, n.matrixWorld.clone());
    if (!n.name.startsWith('Wheel_Assembly_')) return;
    const wheel = n.children.find(c => c.name.includes('276-8106'));
    const gear = n.children.find(c => c.name.includes('276-7573'));
    const center = wheel.getWorldPosition(new THREE.Vector3());
    for (const mesh of [...wheel.children, ...gear.children]) rotating.set(mesh, center);
  });
  assert.equal(rotating.size, 24);
  const frames = [
    pose(0, 0), pose(0, radius), pose(0, -radius), pose(0, 0),
    {...pose(0, 0), odomX: 200, odomY: 100, left: 127, right: 127},
    pose(4, 0), // sideways contact correction, no forward travel
    pose(4, 0, 10), pose(4, 0, 350), pose(4, 0, 0),
    pose(4 + halfTrack, halfTrack, 90) // quarter circle with right wheel stationary
  ];
  const run = {config, frames}, snapshot = structuredClone(run);
  const playback = createWheelPlayback(root, cad, run);
  assert.equal(playback.count, 6);

  function check(index, left, right) {
    playback.update(index);
    root.updateMatrixWorld(true);
    for (const [mesh, initial] of rest) {
      const center = rotating.get(mesh);
      if (!center) {
        assert.ok(mesh.matrixWorld.equals(initial), mesh.name);
        continue;
      }
      const turn = new THREE.Matrix4().makeRotationX(center.x < 0 ? left : right);
      turn.setPosition(center.clone().sub(center.clone().applyMatrix4(turn)));
      const expected = turn.multiply(initial);
      assert.ok(mesh.matrixWorld.elements.every((v, i) => Math.abs(v - expected.elements[i]) < 1e-5),
        'unexpected transform at frame ' + index + ': ' + mesh.name);
    }
  }
  const yawSpin = Math.PI / 18 * halfTrack / radius;
  check(6, -yawSpin, yawSpin);
  check(1, -1, -1);
  check(2, 1, 1);
  check(4, 0, 0);
  check(5, 0, 0);
  check(7, yawSpin, -yawSpin);
  check(9, -Math.PI * halfTrack / radius, 0);
  check(0, 0, 0);
  check(6, -yawSpin, yawSpin);
  assert.deepEqual(run, snapshot);
});
