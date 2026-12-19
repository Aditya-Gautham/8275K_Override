import test from 'node:test';
import assert from 'node:assert/strict';
import {createDriverModel} from '../web/driver-model.mjs';
import {rig} from '../web/mechanism-pose.mjs';

function close(actual, expected, tolerance = 1e-8) {
  assert.ok(Math.abs(actual - expected) <= tolerance, actual + ' != ' + expected);
}

test('straight travel retains full speed; a clockwise pivot turns opposite wheels about the center', () => {
  const {state:s, step} = createDriverModel({settings:{driveResponseMs:0}});
  const speed = Math.PI * 2.75 * 450 / 60;
  step({throttle:1}, 1);
  close(s.speed, speed);
  close(s.y, speed);
  close(s.leftAngle, -speed / 1.375);
  close(s.rightAngle, s.leftAngle);
  step({throttle:-1}, 1);
  close(s.y, 0);
  step({}, .01);
  step({turn:1}, .2);
  assert.ok(s.heading > 0 && s.heading < 36);
  const first = s.heading;
  step({turn:1}, .5);
  close(s.heading - first, 90);
  close(s.x, 0);
  close(s.y, 0);
  assert.ok(s.leftAngle < 0 && s.rightAngle > 0);
  step({throttle:1}, .5);
  close(s.x, speed * .5 * Math.sin(s.heading * Math.PI/180));
  close(s.y, speed * .5 * Math.cos(s.heading * Math.PI/180));
});

test('analog deadband, exponential drive, saturation, wheel response and neutral coast', () => {
  const {step, state:s} = createDriverModel({config:{driveResponseMs:0, wheelRpm:60, wheelDiameterIn:2}});
  step({throttle:10/127, turn:-10/127}, 1);
  close(s.y, 0);
  close(s.heading, 0);
  step({throttle:64/127}, 1);
  close(s.speed, 2 * Math.PI * 26 / 127); // LemLib curve(64) = 26.4975.
  step({throttle:1, turn:1}, .2);
  const oldLeft = s.leftAngle, oldRight = s.rightAngle;
  step({throttle:1, turn:1}, 1);
  close(s.leftAngle - oldLeft, -2 * Math.PI);
  close(s.rightAngle - oldRight, -2 * Math.PI * (18 - 10.75/2)/(18 + 10.75/2));
  const model = createDriverModel();
  const speed = model.step({throttle:1}, .08).speed;
  close(model.step({}, .08).speed, speed / Math.E);
  model.stop();
  close(model.state.speed, 0);
});

test('rolling turns have at least an 18 in center radius; full-speed corners widen in both directions', () => {
  for (const direction of [-1,1]) for (const turn of [-1,1]) for (const throttle of [.62,1]) {
    const {state:s, step} = createDriverModel();
    const input = {throttle:direction*throttle,turn};
    step(input, 1.8);
    const initial = {...s};
    step(input, 1);
    const omega = (s.heading-initial.heading)*turn;
    const radius = Math.abs(s.speed)/(omega*Math.PI/180);
    assert.ok(radius >= 18 - 1e-6);
    assert.ok(omega > 0 && omega <= 120 + 1e-6);
    assert.ok(direction*(s.leftAngle-initial.leftAngle)<0 && direction*(s.rightAngle-initial.rightAngle)<0);
    if (throttle === 1) {
      close(omega,120,1e-5);
      close(radius,25.56,.01);
    } else close(radius,18,1e-5);
    close(Math.hypot(s.x-initial.x,s.y-initial.y),2*radius*Math.sin(omega*Math.PI/360),1e-5);
  }
});

test('a steering tap makes a small correction; coasting, pivot exit and reversal respect wheel travel', () => {
  const {state:s, step} = createDriverModel();
  step({throttle:1}, .6);
  step({throttle:1,turn:1}, .06);
  step({throttle:1}, .6);
  assert.ok(s.heading > 0 && s.heading < 2);
  for (const throttle of [1,0,-1,1]) {
    for (let i=0;i<160;i++) {
      const {heading,leftAngle,rightAngle} = s;
      step({throttle,turn:1},.005);
      const yaw = (s.heading-heading)*Math.PI/180;
      const l = (leftAngle-s.leftAngle)*1.375, r = (rightAngle-s.rightAngle)*1.375;
      close(l-r, yaw*10.75);
      if (throttle || s.speed) assert.ok(Math.abs(yaw)*18 <= Math.abs(l+r)/2 + 1e-9);
      else close(l+r,0);
    }
  }
});

test('cascade has directional response, held commands, and P20 alone below the switch', () => {
  const {state:s, step} = createDriverModel();
  step({raise:true}, .72);
  assert.equal(s.liftMv, 12000);
  close(s.height, 35, .1);
  const paused = s.height;
  step({raise:true, lower:true}, .2);
  close(s.height, paused);
  assert.equal(s.liftMv, 0);
  step({lower:true}, .43);
  assert.equal(s.height, 6);
  assert.equal(s.halfOnly, true);
  assert.equal(s.liftMv, 0);
  assert.equal(s.halfMv, -12000);
  step({}, .01);
  assert.equal(s.halfOnly, false);
  assert.equal(s.halfMv, 0);
  step({raise:true}, 2);
  assert.equal(s.height, 39.5);
});

test('B homes, seats for 200 ms once, ignores repeated edges and cancels on manual input', () => {
  const {state:s, step} = createDriverModel();
  step({home:true}, .1);
  assert.equal(s.homing, false);
  step({raise:true}, .5);
  step({home:true}, 0);
  assert.equal(s.liftMv, -11000);
  step({}, .05);
  assert.equal(s.homing, true);
  step({raise:true}, .05);
  assert.equal(s.homing, false);
  assert.equal(s.liftMv, 12000);
  step({home:true}, 0);
  for (let i = 0; i < 100 && s.height > 6; i++) step({}, .005);
  assert.equal(s.height, 6);
  assert.equal(s.liftMv, -8000);
  step({home:true}, .195);
  assert.equal(s.liftMv, -8000);
  step({home:true}, .005);
  assert.equal(s.homing, false);
  assert.equal(s.liftMv, 0);
  step({home:true}, .1);
  assert.equal(s.liftMv, 0);
});

test('close and open are one-shot jaw strokes with no ongoing intake or spin', () => {
  const {state:s, step,stop} = createDriverModel();
  step({close:true}, 0);
  step({}, .2);
  close(s.jawAngle,0);
  const closed={...s};
  step({close:true}, 1);
  assert.deepEqual(s,closed);
  assert.ok(!('rollerAngle' in s) && !('intake' in s));
  step({open:true}, .05);
  const partial = s.jawAngle;
  assert.ok(partial > 0 && partial < rig.openAngle);
  step({close:true}, .02);
  assert.ok(s.jawAngle < partial);
  const beforeStop=s.jawAngle;
  stop();
  step({}, .3);
  close(s.jawAngle, beforeStop);
  step({open:true}, 0);
  step({}, .3);
  close(s.jawAngle, rig.openAngle);
});

test('commands combine independently; toggles animate once and stop/reset are isolated from the run', () => {
  const run = Object.freeze({config:Object.freeze({bottomHeightIn:7}), frames:Object.freeze([])});
  const model = createDriverModel(run), s = model.state;
  const initial = {...s};
  const all = {toggle:true, close:true, raise:true, throttle:1, turn:-.5};
  model.step(all, .1);
  assert.ok(s.deployed > 0 && s.deployed < 1);
  model.step(all, .2);
  assert.ok(s.y > 0 && s.heading < 0 && s.jawAngle===0 && s.height > 7);
  assert.equal(s.deployed, 1);
  model.step({}, 0);
  model.step({toggle:true, home:true}, .1);
  assert.ok(s.deployed > 0 && s.deployed < 1 && s.homing);
  model.stop();
  assert.ok(s.jawTarget===s.jawAngle && !s.homing && !s.halfOnly);
  const stopped = {...s};
  model.step({}, .25);
  assert.deepEqual(s, stopped);
  model.reset();
  assert.equal(s, model.state);
  assert.deepEqual(s, initial);
});
