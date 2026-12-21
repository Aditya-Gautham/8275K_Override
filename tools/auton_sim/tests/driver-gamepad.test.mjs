import test from 'node:test';
import assert from 'node:assert/strict';
import {execFileSync} from 'node:child_process';
import {createSetup,isV5,neutralGate,profileKey,readPad,validMapping} from '../web/driver-gamepad.mjs';
import {createDriverModel} from '../web/driver-model.mjs';

const pad=()=>({id:'VEX Robotics V5 Controller (Vendor: 2888 Product: 0503)',mapping:'',
  axes:[0,0,0,0,3.28],buttons:Array.from({length:16},()=>({pressed:false})),connected:true,index:2});
// Deliberately unlike a standard Xbox layout: prove that the capture, not an
// assumption about the button numbers, drives the model.
const mapping={throttle:{index:3,sign:-1},turn:{index:0,sign:1},raise:9,lower:8,home:2,r1:3,r2:12};

test('V5 identity, stored mapping and rejection of malformed controller profiles',()=>{
  const p=pad();
  for(const id of [p.id,'V5 GAME PAD','2888-0503-Gamepad'])assert.ok(isV5({id}));
  assert.ok(!isV5({id:'USB wireless controller'}));
  assert.equal(profileKey(p),profileKey({...p,index:42}));
  assert.notEqual(profileKey(p),profileKey({...p,mapping:'standard'}));
  for(const bad of [{},null,{...mapping,home:16},{...mapping,turn:mapping.throttle},
    {...mapping,r1:2},{...mapping,turn:{index:0,sign:0}}])assert.ok(!validMapping(p,bad));
  assert.ok(validMapping(p,mapping));
});

test('guided mapping ignores held or duplicate inputs and learns reversed axes',()=>{
  const capture=createSetup(),p=pad();
  p.buttons[5].pressed=true;
  assert.equal(capture(p).step,0);
  p.buttons[5].pressed=false;capture(p);
  p.axes[3]=-.5;assert.equal(capture(p).step,0);
  p.axes[3]=-.95;assert.equal(capture(p).step,1);
  assert.equal(capture(p).step,1);
  p.axes[3]=0;capture(p);
  p.axes[3]=1;assert.equal(capture(p).step,1);
  p.axes[3]=0;p.axes[0]=.98;assert.equal(capture(p).step,2);
  p.axes[0]=0;capture(p);
  let last;
  for (const [i,b] of [9,8,2,3,12].entries()){
    p.buttons[b].pressed=true;
    assert.equal(capture(p).step,i+3);
    assert.equal(capture(p).step,i+3);
    p.buttons[b].pressed=false;last=capture(p);
    if(i===0){
      p.buttons[b].pressed=true;assert.equal(capture(p).step,3);
      p.buttons[b].pressed=false;capture(p);
    }
  }
  assert.deepEqual(last.map,mapping);
});

test('Stop, disconnect and bad data require a neutral sample before rearming',()=>{
  const p=pad(),g=neutralGate();
  p.axes[3]=-1;
  assert.equal(g.read(p,mapping),null);
  p.axes[3]=0;
  p.buttons[9].pressed=true;
  assert.equal(g.read(p,mapping),null);
  p.buttons[9].pressed=false;
  assert.ok(g.read(p,mapping));
  p.axes[3]=-1;
  assert.equal(g.read(p,mapping).throttle,1);
  p.connected=false;assert.equal(g.read(p,mapping),null);
  p.connected=true;assert.equal(g.read(p,mapping),null);
  p.axes[3]=0;assert.ok(g.read(p,mapping));
  g.reset();p.buttons[3].pressed=true;assert.equal(g.read(p,mapping),null);
  p.buttons[3].pressed=false;assert.ok(g.read(p,mapping));
  p.axes[0]=NaN;assert.equal(g.read(p,mapping),null);
  p.axes[0]=.9;assert.equal(g.read(p,mapping),null);
});

test('V5 HID through the compiled robot decisions drives the simulator, including R1/R2 and B',()=>{
  const profile=JSON.parse(execFileSync('python3',['-c',
    'import json,driver_profile;print(json.dumps(driver_profile.build_profile()))'],
    {cwd:new URL('../',import.meta.url),encoding:'utf8'}));
  const robot=createDriverModel({config:profile.config},profile),s=robot.state,p=pad();
  const step=(dt,...buttons)=>{
    p.buttons.forEach((b,i)=>{b.pressed=buttons.includes(i);});
    robot.step(readPad(p,mapping),dt);
  };
  step(.01);
  p.axes[3]=-1;p.axes[0]=.7;
  step(.24,9,3);
  assert.ok(s.speed>0 && s.y>0 && s.heading>0);
  assert.ok(s.height>10 && s.liftMv===12000 && s.clawDrive===1 && s.jawAngle===0);
  p.axes[3]=p.axes[0]=0;
  step(.02);assert.equal(s.clawDrive,1);
  step(.02,3);assert.equal(s.clawDrive,0);
  step(.02);step(.02,3);assert.equal(s.clawDrive,1);
  step(.05,12,2);
  assert.equal(s.clawDrive,-1);assert.equal(s.liftMv,-11000);
  const partial=s.jawAngle;
  step(.15);assert.equal(s.clawDrive,-1);assert.ok(s.jawAngle>partial);
  assert.equal(s.height,6);assert.equal(s.liftMv,-8000);
  step(.22);assert.equal(s.clawDrive,-1);assert.equal(s.homing,false);
  step(.58);assert.equal(s.clawDrive,0);
  step(.1,12);assert.equal(s.clawDrive,-1);
  step(1,12);assert.equal(s.clawDrive,0);
  step(.1,12);assert.equal(s.clawDrive,0); // Holding R2 cannot restart the pulse.
  step(.01);step(.01,12);assert.equal(s.clawDrive,-1);
  step(1);assert.equal(s.clawDrive,0);
  step(.01,8);assert.equal(s.liftMv,0);assert.equal(s.halfMv,-12000);
  step(.01,8,9);assert.equal(s.halfMv,0);
  robot.stop();step(.1,3);assert.equal(s.clawDrive,0);
});
