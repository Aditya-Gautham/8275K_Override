// Node owns Rapier, C++ owns route/controllers. Dedicated fd3/fd4 carry steps;
// stdout remains telemetry only. No wall-clock time advances simulation time.
import fs from 'node:fs';
import {spawn,spawnSync} from 'node:child_process';
import {perimeters} from './field.mjs';
import {wallFit} from './robot-geometry.mjs';
import {createInterface} from 'node:readline';
import {CollisionWorld,COLLISION_LIMITS} from './collision-world.mjs';
const [binary,settingsText,...args]=process.argv.slice(2),settings=JSON.parse(settingsText);
const model=JSON.parse(fs.readFileSync(new URL('./web/assets/robot-collision.json',import.meta.url)));
const world=await CollisionWorld.create(settings,model);
let fit=null;
if(settings.fitStart) {
  // Ask the same compiled routine for its actual seed, including helper calls.
  const probe=args.slice(0,-1);probe[3]='5';
  const preview=spawnSync(binary,probe,{encoding:'utf8',timeout:5000});
  const seed=preview.stdout?.split('\n').filter(line=>line.startsWith('{')).map(line=>JSON.parse(line))
    .findLast(r=>r.record==='frame' && r.t===0);
  if(seed)fit=wallFit(model,seed,perimeters[settings.perimeter].inside,settings.routeOffsetY);
}
const child=spawn(binary,[...args,String(fit?.dx??0),String(fit?.dy??0)],{stdio:['ignore','pipe','pipe','pipe','pipe']});
const samples=new Map();let failure=null,stderr='',eventsSent=0,lastTime=0;
const emit=r=>process.stdout.write(JSON.stringify(r)+'\n');
function sendEvents(){while(eventsSent<world.events.length)emit({record:'event',...world.events[eventsSent++]});}
createInterface({input:child.stdio[3]}).on('line',line=>{
  try {
    if(failure)throw Error(failure);
    const fields=line.trim().split(/\s+/).map(Number);
    if(fields.length!==11)throw Error('Malformed collision request');
    const request=Object.fromEntries(['seq','t','dt','x','y','heading','dx','dy','dh','line','motion'].map((key,i)=>[key,fields[i]]));
    const result=world.step(request);lastTime=request.t+request.dt;samples.set(lastTime,result);sendEvents();
    child.stdio[4].write(`OK ${result.seq} ${result.x} ${result.y} ${result.heading} ${result.vx} ${result.vy} ${result.omega} ${result.contacts.length} ${result.maxPenetrationIn}\n`);
  } catch(error) {failure=String(error.message);sendEvents();child.stdio[4].write('ERR '+failure.replace(/[\r\n]/g,' ')+'\n');}
});
createInterface({input:child.stdout}).on('line',line=>{
  if(!line.startsWith('{'))return;
  try {
    const r=JSON.parse(line);
    if(r.record==='frame') {
      const sample=samples.get(r.t);r.contacts=sample?.contacts??[];
      r.actualVx=sample?.vx??0;r.actualVy=sample?.vy??0;r.actualOmega=sample?.omega??0;
      r.maxPenetrationIn=sample?.maxPenetrationIn??0;
    }
    if(r.record==='config'){
      if(fit?.dx||fit?.dy)r.startFit=fit;
      r.robotCollisions='fixed';r.collisionProxyCount=model.colliders.length;r.collisionSolver=COLLISION_LIMITS;
      r.robotContact={friction:.55,restitution:0,massInertia:'uncalibrated geometry-derived',verticalMotion:false};
    }
    emit(r);
  } catch(error){failure='Malformed host telemetry: '+error.message;child.kill('SIGTERM');}
});
child.stderr.on('data',data=>{stderr=(stderr+data).slice(-8000);});
child.stdio[4].on('error',error=>{failure??='Collision response pipe closed: '+error.message;});
child.on('error',error=>{failure=error.message;});
const deadline=setTimeout(()=>{failure='Collision host exceeded wall-clock deadline';child.kill('SIGKILL');},Math.max(30000,settings.maxSeconds*2000+15000));
process.on('SIGTERM',()=>{child.kill('SIGTERM');});
const code=await new Promise(resolve=>child.on('close',resolve));clearTimeout(deadline);
world.finish(lastTime);sendEvents();
emit({record:'event',t:lastTime,line:0,type:'collision-summary',state:failure?'FAULT':'FINISHED',
  hostSteps:world.sequence,physicsSteps:world.physicsSteps,maxPenetrationIn:world.maxPenetrationIn,
  text:`Collision solver: ${world.sequence} host steps, ${world.physicsSteps} physics substeps; maximum penetration ${world.maxPenetrationIn.toFixed(5)} in`});
if(failure)emit({record:'event',t:lastTime,line:0,type:'error',state:'PHYSICS_FAULT',text:failure});
if(stderr)process.stderr.write(stderr);
world.dispose();process.exitCode=failure?3:(code??3);
