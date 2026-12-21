// Explicit ESM entry works on both Node 22 and Node 26 (0.17's package main is CJS).
import RAPIER from '@dimforge/rapier3d-compat/rapier.es.js';
import {makeField,dimensions} from './field.mjs';
import {goalRadius,pinProfile,cupProfile} from './web/field-geometry.mjs';
import {nearestPickup,nearestGoal,loaderInventory,cupKnockoverSequences,dockIntakePlayback} from './interactions.mjs';
import {gripHeight,rig} from './web/mechanism-pose.mjs';
import {configureGoalStacks,goalStackLayout} from './stacks.mjs';
import {addRobotColliders} from './robot-geometry.mjs';
const M=.0254, RAD=Math.PI/180;
// All physics runs in meters, seconds, kilograms; recording/UI remains inches.
const vec=(x,y,z)=>({x:x*M,y:y*M,z:z*M});
const add=(a,b)=>({x:a.x+b.x,y:a.y+b.y,z:a.z+b.z});
const sub=(a,b)=>({x:a.x-b.x,y:a.y-b.y,z:a.z-b.z});
const scale=(a,s)=>({x:a.x*s,y:a.y*s,z:a.z*s});
const length=a=>Math.hypot(a.x,a.y,a.z);
function mul(a,b) {return {w:a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z,x:a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,y:a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x,z:a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w};}
function rotate(q,v) {const p=mul(mul(q,{...v,w:0}),{x:-q.x,y:-q.y,z:-q.z,w:q.w});return {x:p.x,y:p.y,z:p.z};}
export const yaw=h=>({x:0,y:0,z:-Math.sin(h*RAD/2),w:Math.cos(h*RAD/2)});
function orientation(o) {return mul(yaw(o.heading??0),{x:-Math.sin((o.tilt??0)*RAD/2),y:0,z:0,w:Math.cos((o.tilt??0)*RAD/2)});}
const inverse=q=>({x:-q.x,y:-q.y,z:-q.z,w:q.w});

function collider(world,body,desc) {
  desc.setFriction(.55).setRestitution(.05);
  return world.createCollider(desc,body);
}
// Hollow shapes consist of independent convex sectors, NEVER a filled hull.
function hollow(world,body,levels,innerR,segments=16,outerR=(_,r)=>r) {
  for(let layer=0;layer<levels.length-1;layer++)for(let i=0;i<segments;i++) {
    const points=[];
    for(const [z,outer] of [levels[layer],levels[layer+1]])for(const isOuter of [false,true])for(const a of [i*2*Math.PI/segments,(i+1)*2*Math.PI/segments]) {
      const radius=isOuter?outerR(a,outer):innerR(z,outer);
      points.push(radius*Math.cos(a)*M,radius*Math.sin(a)*M,z*M);
    }
    collider(world,body,RAPIER.ColliderDesc.convexHull(new Float32Array(points)));
  }
}
function solid(world,body,levels) {
  // Piecewise convex segments preserve flange and tapered ends.
  for(let j=0;j<levels.length-1;j++) {
    const points=[];
    for(const [z,r] of [levels[j],levels[j+1]])for(let k=0;k<12;k++)points.push(r*Math.cos(k*Math.PI/6)*M,r*Math.sin(k*Math.PI/6)*M,z*M);
    collider(world,body,RAPIER.ColliderDesc.convexHull(new Float32Array(points)));
  }
}
export function buildWorld(field) {
  const world=new RAPIER.World({x:0,y:0,z:-9.81});
  world.timestep=.005;world.numSolverIterations=8;
  const floor=world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(0,0,-.1*M));
  floor.userData={id:'floor',kind:'floor'};
  collider(world,floor,RAPIER.ColliderDesc.cuboid(72*M,72*M,.1*M));
  const d=field.dimensions,half=d.inside/2,t=d.wallThickness,h=d.wallHeight;
  for(let axis=0;axis<2;axis++)for(const sign of [-1,1]) {
    const body=world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(axis?0:sign*(half+t/2)*M,axis?sign*(half+t/2)*M:0,h/2*M));
    body.userData={id:`wall-${axis?'Y':'X'}-${sign}`,kind:'wall'};
    collider(world,body,RAPIER.ColliderDesc.cuboid((axis?half:t/2)*M,(axis?t/2:half)*M,h/2*M));
  }
  for(const g of field.goals) {
    const body=world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(g.x*M,g.y*M,0));
    body.userData={id:g.id,kind:'goal'};
    const base=g.height-3.25;
    if(base>0)hollow(world,body,[[0,2.805],[base,2.805]],()=>1.185,32,(a,r)=>r/Math.max(Math.abs(Math.cos(a)),Math.abs(Math.sin(a))));
    hollow(world,body,[[base,2.805],[base+.39,2.805],[g.height,1.745]],()=>1.185,32,(a,r)=>goalRadius(r,a));
  }
  for(const g of field.loaders??[]) {
    const body=world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(g.x*M,g.y*M,0).setRotation(yaw(g.heading??0)));
    body.userData={id:g.id,kind:'loader'};
    const height=g.height-d.loaderExitHeight;
    // Conservative panel colliders, not the detailed chute/fitting CAD.
    for(const x of [-1.78,1.78])collider(world,body,RAPIER.ColliderDesc.cuboid(.06*M,d.loaderDepth/2*M,height/2*M).setTranslation(x*M,0,(g.height+d.loaderExitHeight)/2*M));
    collider(world,body,RAPIER.ColliderDesc.cuboid(d.loaderWidth/2*M,.06*M,11.85/2*M).setTranslation(0,-1.81*M,11.85/2*M));
    collider(world,body,RAPIER.ColliderDesc.cuboid(3.39/2*M,.06*M,height/2*M).setTranslation(0,1.77*M,(g.height+d.loaderExitHeight)/2*M));
  }
  for(const g of field.toggles??[]) {
    const body=world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(g.x*M,g.y*M,d.toggleAxisHeight*M).setRotation(yaw(g.heading??0)));
    body.userData={id:g.id,kind:'toggle'};
    collider(world,body,RAPIER.ColliderDesc.cuboid(d.toggleLength/2*M,.90*M,d.toggleSectionHeight/2*M));
  }
  return world;
}
export function addObject(world,object) {
  const body=world.createRigidBody(RAPIER.RigidBodyDesc.dynamic().setTranslation(object.x*M,object.y*M,object.z*M)
    .setRotation(orientation(object)).setCcdEnabled(true).setLinearDamping(.15).setAngularDamping(.3));
  body.userData={id:object.id,kind:object.kind};
  if(object.kind==='cup')hollow(world,body,cupProfile,(_,r)=>r-dimensions.cupWall,12);
  else solid(world,body,pinProfile);
  // Set total mass explicitly; these are provisional rather than density measurements.
  const mass=object.kind==='cup'?.060:.090;
  let volumeMass=0;for(let i=0;i<body.numColliders();i++)volumeMass+=body.collider(i).mass();
  for(let i=0;i<body.numColliders();i++)body.collider(i).setMass(body.collider(i).mass()/volumeMass*mass);
  body.recomputeMassPropertiesFromColliders();
  return {object,body};
}
export function graspPoint(frame,settings,bottom=0) {
  const h=frame.heading*RAD;
  return {x:frame.x-9*Math.sin(h),y:frame.y+settings.routeOffsetY-9*Math.cos(h),
    z:gripHeight(Math.max(bottom,frame.height),settings)};
}
// Quick playback retains route execution and field layout, not contact or scoring.
function routePreview(trace,field) {
  const objects=field.objects.map(o=>{
    const {x,y,z,w}=orientation(o);
    return [o.x,o.y,o.z,x,y,z,w];
  });
  for(const f of trace.frames){
    const {x,y,z}=graspPoint(f,trace.settings,trace.config.bottomHeightIn);
    f.grip=[x,y,z];
  }
  const warnings=[{t:0,line:0,code:'PREVIEW',text:'Route preview: no chassis collisions, moving pieces, matchloads, or scoring.'}];
  for(const event of trace.events)if(['error','unsupported','warning'].includes(event.type))
    warnings.push({t:event.t,line:event.line,code:'SOURCE',text:event.text});
  return {...trace,field,warnings,placements:[],objectIds:field.objects.map(o=>o.id),
    objectStates:trace.frames.map(()=>objects),physics:{robotCollision:false,scoreValidation:false}};
}
export async function simulate(trace) {
  const settings=trace.settings;
  // Old saved traces without this setting retain their original contact model.
  const assisted=settings.interactionMode==='nearest-combo';
  const field=makeField(settings.preset,settings.fieldRotationDeg??0,settings.perimeter??'metal');
  configureGoalStacks(field,settings);
  if(trace.preview)return routePreview(trace,field);
  await RAPIER.init();
  const first=trace.frames[0];
  let closed=trace.config.initialClawClosed??first.clawClosed;
  const grasp=f=>graspPoint(f,settings,trace.config.bottomHeightIn);
  const {commands:clawCommands,misses}=assisted?dockIntakePlayback(trace,field,grasp):{
    commands:trace.events.filter(e=>e.type==='claw'&&['OPEN','CLOSED'].includes(e.state)),misses:[]
  };
  const hasClawCommands=trace.events.some(e=>e.type==='claw'&&['OPEN','CLOSED'].includes(e.state));
  const feeds=assisted?loaderInventory(field,trace.frames,clawCommands,grasp,settings,closed):[];
  field.loaderSupplies=feeds.map(({loader,objects,start,readyAt})=>({
    loaderId:loader.id,objectIds:objects.map(o=>o.id),startMs:trace.frames[start].t,readyAtMs:readyAt
  }));
  for(const feed of feeds)field.objects.push(...feed.objects);
  const world=buildWorld(field);
  const items=field.objects.map(o=>addObject(world,o));
  const byId=new Map(items.map(i=>[i.object.id,i]));
  for(const {object,body} of items){
    if(object.sourceLoaderId){
      body.setBodyType(RAPIER.RigidBodyType.KinematicPositionBased,true);
      body.setEnabled(false);
    }else if(object.comboGroup){
      // Rest until contacted, including by the moving CAD chassis.
      body.sleep();
    }
  }
  const warnings=[],events=trace.events.slice(),states=[];
  const placements=[],scoredIds=new Set(),goalLevels=new Map();
  const removedIds=new Set();
  const knockovers=assisted?cupKnockoverSequences(trace):[];
  const emptyCloses=new Map(knockovers.map(s=>[s.close,s]));
  const knockoverFinishes=new Map(knockovers.filter(s=>s.finish).map(s=>[s.finish,s]));
  const goalContents=new Map();
  // Already-scored scenario pieces are fixed illustrative fixtures. They must
  // neither fall out of the display stack nor become candidates for pickup.
  for(const {object,body} of items)if(object.preScored) {
    body.setBodyType(RAPIER.RigidBodyType.KinematicPositionBased,true);
    scoredIds.add(object.id);
    const contents=goalContents.get(object.initialGoalId)??[];
    contents.push(object.id);goalContents.set(object.initialGoalId,contents);
    goalLevels.set(object.initialGoalId,contents.length);
  }
  let assistedHeld=[];
  const warn=(t,code,text,line=0)=>{warnings.push({t,code,text,line});};
  for(const miss of misses)warn(miss.t,miss.code,miss.text,miss.line);
  const robotCollision=settings.robotCollisions==='fixed';
  warn(0,'MODEL',robotCollision?
    'Walls, goals and loaders constrain the chassis and rear aligner. The resolved chassis pushes loose pieces without receiving feedback from them. Upper mechanisms, tipping and toggle hinges are not modeled.':
    'Robot collision response is disabled. The browser may show current-frame CAD drivetrain/aligner overlaps in red; contacts are not logged and do not alter this route. No whole-robot clearance verdicts.');
  if(trace.config.dockingEnabled)warn(0,'DOCKING_MODEL',`Assumed guided matchloader stop at route (${trace.config.dockX}, ${trace.config.dockY}) inches. Contact requires approaching from higher Y, within ±${trace.config.dockHalfWidthIn} inch of dock X and ±${trace.config.dockHeadingToleranceDeg}° nose heading. Contact centers X and blocks reverse travel; ideal tracking pods follow constrained travel. No automatic odometry reset, heading alignment, wheel-slip or general robot collision model.`);
  warn(0,'TIMING','Drive response, lift rates, object mass/contact and grasp dynamics are assumed, not hardware predictions.');
  if(!settings.gripOffsetMeasured)warn(0,'GRIP_HEIGHT',`Grip Z offset ${settings.gripOffsetZ} in is unmeasured. Pickup/scoring warnings are provisional.`);
  warn(0,'FIELD',`VEX Appendix A dimensions; field rotated ${field.rotationDeg}° CCW, route unchanged. Dimension-based reconstruction, not imported CAD. Cluster nesting, fine details and contact remain approximate.`);
  if(settings.preset==='skills'&&!assisted)warn(0,'MATCHLOADS','Contact-physics mode has no human-feed model. Select assisted pickup for staged matchloads.');
  if(assisted)warn(0,'ASSISTED_INTERACTIONS','Only reachable upright assemblies and staged matchloads can be held. Jaw centering, nesting and placement are illustrative.');
  let held=null,gripLocal=null,heldRelativeRotation=null,priorGrip=null,lagWarned=false,matchloadCount=0;
  // Replay the resolved CAD body, not the odometry track, in the object world.
  // This is one-way coupling: loose pieces cannot change the controller trace.
  let pusher;
  if(robotCollision) {
    const {readFileSync}=await import('node:fs');
    const model=JSON.parse(readFileSync(new URL('./web/assets/robot-collision.json',import.meta.url)));
    pusher=world.createRigidBody(RAPIER.RigidBodyDesc.kinematicPositionBased()
      .setTranslation(first.x*M,(first.y+settings.routeOffsetY)*M,0).setRotation(yaw(first.heading)));
    addRobotColliders(world,pusher,model);
  }
  let grip=grasp(first);
  if(closed&&settings.preload!=='none') {
    const object={id:'PRELOAD',kind:settings.preload,color:'red',...grip,heading:first.heading,tilt:0,evidence:'user-selectable preload; placement at grip assumed'};
    const item=addObject(world,object);items.push(item);byId.set(object.id,item);field.objects.push(object);
    held=item;gripLocal={x:0,y:0,z:0};heldRelativeRotation={x:0,y:0,z:0,w:1};
    if(assisted) {
      assistedHeld=[{item,offsetZ:0}];
      item.body.setBodyType(RAPIER.RigidBodyType.KinematicPositionBased,true);
    }
    if(grip.z<(object.kind==='cup'?3.24:3.25))warn(0,'PRELOAD_INTERSECTION','Preload starts below floor at this grip offset. Adjust grip height/preload.');
  }
  function stageFeed(f,index){
    const feed=feeds[matchloadCount];
    if(!feed||index<feed.start||feed.ready)return;
    const start=trace.frames[feed.start].t;
    feed.ready=f.t>=feed.readyAt;
    const remaining=feed.ready?0:(feed.readyAt-f.t)/(feed.readyAt-start);
    for(const o of feed.objects){
      const {body}=byId.get(o.id);
      if(!body.isEnabled())body.setEnabled(true);
      const p=vec(o.x,o.y,o.z+remaining*field.dimensions.loaderHeight);
      body.setTranslation(p,true);body.setNextKinematicTranslation(p);
    }
  }
  function positionAssembly(f) {
    for(const {item,offsetZ,from,start} of assistedHeld) {
      // Ease the actual piece into the jaws over the displayed closing stroke.
      const u=from?Math.min(1,Math.max(0,(f.t-start)/rig.jawMs)):1;
      const target=vec(grip.x,grip.y,grip.z+offsetZ);
      const p=u===1?target:add(from,scale(sub(target,from),u*u*(3-2*u))),q=yaw(f.heading);
      item.body.setTranslation(p,true);item.body.setNextKinematicTranslation(p);
      item.body.setRotation(q,true);item.body.setNextKinematicRotation(q);
    }
  }
  function capture(f) {
    if(held)return; // Repeated CLOSE retains the current assembly, not another one.
    if(assisted) {
      const position=o=>{
        const p=byId.get(o.id).body.translation();
        return {x:p.x/M,y:p.y/M,z:p.z/M};
      };
      const stock=feeds[matchloadCount];
      const loader=stock?.ready&&nearestGoal([stock.loader],grip,settings.captureRadius??2);
      let pickup;
      if(loader&&Math.abs(grip.z-stock.objects[0].z)<=(settings.captureHalfHeight??2)){
        pickup={objects:stock.objects,distanceIn:loader.distanceIn,loaderId:loader.goal.id};
        matchloadCount++;
        events.push({t:f.t,line:f.line,type:'matchload',state:'COLLECTED',loaderId:loader.goal.id,
          objectIds:pickup.objects.map(o=>o.id),assisted:true,
          text:`Matchload ${matchloadCount}: ${pickup.objects.map(o=>o.kind).join(' + ')} from ${loader.goal.id}`});
      }else pickup=nearestPickup(field.objects,position,grip,new Set([...scoredIds,...removedIds]),settings);
      if(!pickup){warn(f.t,'EMPTY_GRAB','No upright combo, single pin or staged matchload within claw reach.',f.line);return;}
      assistedHeld=pickup.objects.map((o,index)=>{
        const item=byId.get(o.id);
        return {item,offsetZ:index*dimensions.comboPitch,from:item.body.translation(),start:f.t};
      });
      for(const {item} of assistedHeld)item.body.setBodyType(RAPIER.RigidBodyType.KinematicPositionBased,true);
      held=assistedHeld[0].item;
      positionAssembly(f);
      events.push({t:f.t,line:f.line,type:'grasp',state:'HELD',objectId:held.object.id,
        objectIds:pickup.objects.map(o=>o.id),distanceIn:pickup.distanceIn,assisted:true,
        ...(pickup.loaderId?{loaderId:pickup.loaderId}:{}),
        text:`Pick up ${pickup.objects.map(o=>o.id).join(' + ')} (${pickup.distanceIn.toFixed(2)} in from grip)`});
      return;
    }
    const g=vec(grip.x,grip.y,grip.z);
    const candidates=items.filter(i=>{const p=i.body.translation();return !scoredIds.has(i.object.id)&&Math.hypot(p.x-g.x,p.y-g.y)<=settings.captureRadius*M&&Math.abs(p.z-g.z)<=settings.captureHalfHeight*M;});
    if(!candidates.length) {warn(f.t,'EMPTY_GRAB','Claw closed with no object center inside the provisional capture region.',f.line);return;}
    if(candidates.length>1)warn(f.t,'AMBIGUOUS_GRAB',`${candidates.length} candidates; nearest center selected.`,f.line);
    candidates.sort((a,b)=>length(sub(a.body.translation(),g))-length(sub(b.body.translation(),g)));
    held=candidates[0];const q=yaw(f.heading);
    gripLocal=rotate(inverse(q),sub(held.body.translation(),g));
    heldRelativeRotation=mul(inverse(q),held.body.rotation());lagWarned=false;
    events.push({t:f.t,line:f.line,type:'grasp',text:`Grasp ${held.object.id}`,state:'HELD'});
  }
  function release(f) {
    if(!held) {warn(f.t,'EMPTY_RELEASE','Claw opened with no captured object.',f.line);return;}
    if(assisted) {
      positionAssembly(f);
      const near=nearestGoal(field.goals,grip,settings.scoreRadius??6);
      const objectIds=assistedHeld.map(h=>h.item.object.id);
      events.push({t:f.t,line:f.line,type:'release',state:'RELEASED',objectId:held.object.id,objectIds,
        assisted:true,text:`Release ${objectIds.join(' + ')}${near?` at ${near.goal.id}`:' away from a goal (drop)'}`});
      if(near) {
        const {goal}=near,level=goalLevels.get(goal.id)??0;
        const layout=goalStackLayout(goal,level,assistedHeld.map(h=>h.item.object));
        for(const {object,z} of layout) {
          const item=assistedHeld.find(h=>h.item.object.id===object.id).item;
          const p=vec(goal.x,goal.y,z);
          item.body.setTranslation(p,true);item.body.setNextKinematicTranslation(p);
          item.body.setRotation(yaw(0),true);item.body.setNextKinematicRotation(yaw(0));
          scoredIds.add(item.object.id);
        }
        goalLevels.set(goal.id,level+1);
        goalContents.set(goal.id,[...(goalContents.get(goal.id)??[]),...layout.map(p=>p.object.id)]);
        const placement={t:f.t,line:f.line,goalId:goal.id,objectIds,level:level+1,
          bottomToTop:layout.map(p=>p.object.id),comboOrder:layout.map(p=>p.object.kind).join('-'),assisted:true};
        placements.push(placement);
        events.push({...placement,type:'illustrative-score',state:'PLACED',
          text:`Illustrative placement ${placements.length}: ${objectIds.join(' + ')} on ${goal.id} (not official points)`});
      } else {
        // Last held transform is retained, then gravity/contact resume.
        for(const {item} of assistedHeld) {
          item.body.setBodyType(RAPIER.RigidBodyType.Dynamic,true);
          item.body.resetForces(true);item.body.resetTorques(true);
        }
        warn(f.t,'OFF_GOAL','Released away from every goal interaction zone; pieces dropped, not scored.',f.line);
      }
      assistedHeld=[];held=null;return;
    }
    const p=held.body.translation();
    const goal=nearestGoal(field.goals,{x:p.x/M,y:p.y/M})?.goal;
    if(!goal) {
      warn(f.t,'OFF_GOAL','Released with no goal in the scenario.',f.line);
      held.body.resetForces(true);held.body.resetTorques(true);held=null;return;
    }
    const offset=Math.hypot(goal.x-p.x/M,goal.y-p.y/M);
    events.push({t:f.t,line:f.line,type:'release',state:'RELEASED',text:`Release ${held.object.id}: carriage ${f.height.toFixed(2)} in; target ${f.targetHeight.toFixed(2)} in; nearest ${goal.id} ${offset.toFixed(2)} in away`,objectId:held.object.id});
    if(offset>1.185)warn(f.t,'OFF_GOAL',`Release center is ${offset.toFixed(2)} in from ${goal.id}'s center (opening radius 1.185 in). Not a score verdict.`,f.line);
    if(Math.abs(f.height-f.targetHeight)>.5)warn(f.t,'LIFT_IN_TRANSIT',`Release before lift target: actual estimate ${f.height.toFixed(2)} / target ${f.targetHeight.toFixed(2)} in.`,f.line);
    held.body.resetForces(true);held.body.resetTorques(true);held=null;
  }
  function removeTopCup(f,sequence) {
    const placement=placements.findLast(p=>p.t===sequence.release.t&&p.line===sequence.release.line);
    const contents=goalContents.get(placement?.goalId)??[];
    const top=items.find(i=>i.object.id===contents.at(-1));
    if(!placement||top?.object.kind!=='cup'||!placement.objectIds.includes(top.object.id)) {
      warn(f.t,'KNOCKOVER_NO_CUP','Marked knock-over finished, but the released combo has no top cup on its goal. Nothing removed.',f.line);
      return;
    }
    const id=top.object.id;
    removedIds.add(id);scoredIds.delete(id);top.body.setEnabled(false);
    goalContents.set(placement.goalId,contents.filter(o=>o!==id));
    events.push({t:f.t,line:f.line,type:'cup-knockover',state:'REMOVED',objectId:id,goalId:placement.goalId,
      assisted:true,text:`Remove top cup ${id}; leave the pin on ${placement.goalId} (scripted illustration, not collision validation)`});
  }
  let previous=first, belowWarned=false;
  let nextCommand=0;
  for(let index=0;index<trace.frames.length;index++) {
    const f=trace.frames[index];
    grip=grasp(f);
    stageFeed(f,index);
    const dt=(f.t-previous.t)/1000;
    if(hasClawCommands) {
      // Legacy closes are instantaneous; latched dock intake may be replayed at first reach.
      while(nextCommand<clawCommands.length&&clawCommands[nextCommand].t<=f.t) {
        const command=clawCommands[nextCommand++];
        const nextClosed=command.state==='CLOSED';
        if(closed===nextClosed&&!command.dockCapture)continue;
        closed=nextClosed;
        const context={...f,t:command.t,line:command.line};
        if(emptyCloses.has(command)) {
          events.push({t:command.t,line:command.line,type:'empty-close',state:'CLOSED',assisted:true,
            text:'Close empty claw for cup knock-over; no pickup or matchload supply'});
        }else if(knockoverFinishes.has(command))removeTopCup(context,knockoverFinishes.get(command));
        else closed?capture(context):release(context);
      }
    } else if(f.clawClosed!==closed) {closed=f.clawClosed;closed?capture(f):release(f);}
    if(f.height<trace.config.bottomHeightIn-.05&&!belowWarned) {belowWarned=true;warn(f.t,'BELOW_REFERENCE','Estimated lift is below its calibrated bottom; physical carriage marker is clamped at bottom. String payout/slack is not modeled.',f.line);}
    if(held&&assisted) {
      positionAssembly(f);
    } else if(held) {
      const q=yaw(f.heading),target=add(vec(grip.x,grip.y,grip.z),rotate(q,gripLocal));
      const error=sub(target,held.body.translation());
      const targetVelocity=priorGrip&&dt>0?scale(sub(target,priorGrip),1/dt):{x:0,y:0,z:0};
      // Force-limited grip: a dynamic object still collides with goals/floor.
      // No teleporting a held object through obstacles. Large lag is a warning.
      let force=add(scale(error,180),scale(sub(targetVelocity,held.body.linvel()),3));
      force.z+=held.body.mass()*9.81;
      const n=length(force);if(n>25)force=scale(force,25/n);
      held.body.resetForces(true);held.body.addForce(force,true);
      const desired=mul(q,heldRelativeRotation),err=mul(desired,inverse(held.body.rotation()));
      const sg=err.w>=0?1:-1;
      let torque=sub(scale({x:err.x,y:err.y,z:err.z},.8*sg),scale(held.body.angvel(),.015));
      const tn=length(torque);if(tn>.5)torque=scale(torque,.5/tn);
      held.body.resetTorques(true);held.body.addTorque(torque,true);
      if(length(error)>3*M&&!lagWarned) {lagWarned=true;warn(f.t,'GRASP_LAG','Held object lags grip by >3 in (contact or assumed grip dynamics); it is not teleported through obstacles.',f.line);}
      priorGrip=target;
    } else priorGrip=null;
    if(dt>0) {
      if(pusher) {
        pusher.setNextKinematicTranslation(vec(f.x,f.y+settings.routeOffsetY,0));
        pusher.setNextKinematicRotation(yaw(f.heading));
      }
      world.timestep=dt;world.step();
    }
    const frame=items.map(({object,body})=>{
      if(!body.isEnabled())return null;
      const p=body.translation(),q=body.rotation();
      return [p.x/M,p.y/M,p.z/M,q.x,q.y,q.z,q.w].map(n=>+n.toFixed(4));
    });
    states.push(frame);
    f.grip=[grip.x,grip.y,grip.z]; f.held=held?.object.id??null;
    const pending=field.loaderSupplies[matchloadCount];
    f.matchloadsTaken=matchloadCount;
    f.loaderStock=pending&&f.t>=pending.startMs?{
      loaderId:pending.loaderId,objectIds:pending.objectIds,ready:f.t>=pending.readyAtMs
    }:null;
    f.heldIds=assisted?assistedHeld.map(h=>h.item.object.id):held?[held.object.id]:[];
    f.scoredIds=[...scoredIds];f.placedCount=placements.length;
    f.removedIds=[...removedIds];
    f.goalContents=Object.fromEntries(goalContents);
    previous=f;
  }
  for(const event of trace.events)if(['error','unsupported','warning'].includes(event.type))warn(event.t,'SOURCE',event.text,event.line);
  for(const motion of trace.motions)if(['TIMEOUT','EXECUTION_FAULT','SENSOR_FAULT','CANCELLED'].includes(motion.exit))warn(motion.end,'MOTION',`${motion.kind} ${motion.exit}; simulated outcome, not hardware validation.`,motion.line);
  for(const motion of trace.motions) {
    const contacts=trace.frames.filter(f=>f.t>=motion.start&&f.t<=motion.end).flatMap(f=>f.contacts??[]);
    motion.contactObstacles=[...new Set(contacts.map(c=>c.obstacleId))];
    if(motion.exit==='TIMEOUT'&&contacts.length)warn(motion.end,'CONTACT_TIMEOUT',
      `Contact with ${motion.contactObstacles.join(', ')} occurred during this timed-out move; coincidence, not proof of the only cause.`,motion.line);
  }
  const routeEnd=events.find(e=>e.type==='route-end')?.t??trace.frames.at(-1).t;
  const matchLimit=settings.preset==='skills'?60000:15000;
  if(routeEnd>matchLimit)warn(matchLimit,'DURATION',`Routine exceeds ${matchLimit/1000} s. Preview continues for inspection, not competition validation.`);
  // Each recorded column belongs to exactly one piece for the whole run.
  world.free();
  return {...trace,field,objectStates:states,objectIds:items.map(i=>i.object.id),events:events.sort((a,b)=>a.t-b.t),warnings,placements,
    physics:{engine:'Rapier 0.17.3',interactionMode:assisted?'nearest-combo':'physics',matchloadSupply:assisted?'staged':'none',matchloadCount,
      stepMs:5,gravity:9.81,friction:.55,restitution:.05,pinMassKg:.09,cupMassKg:.06,robotCollision,
      loosePieceResponse:robotCollision?'one-way CAD push':'off',
      collisionCoverage:robotCollision?'drivetrain-and-aligner / fixed-field':'preview-only',
      maxRobotPenetrationIn:Math.max(0,...trace.frames.map(f=>f.maxPenetrationIn??0)),scoreValidation:false}};
}
if(typeof process!=='undefined'&&process.argv[1]&&import.meta.url===new URL(process.argv[1],'file:///').href) {
  let input='';for await(const chunk of process.stdin)input+=chunk;
  process.stdout.write(JSON.stringify(await simulate(JSON.parse(input))));
}
