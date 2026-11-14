// Planar contact response. No robot motors, field toggles, or game-piece dynamics.
import RAPIER from '@dimforge/rapier3d-compat/rapier.es.js';
import {buildWorld,yaw} from './physics.mjs';
import {makeField} from './field.mjs';
import {addRobotColliders,BLOCKING_KINDS,METERS_PER_INCH as M} from './robot-geometry.mjs';
const RAD=Math.PI/180;
export const COLLISION_LIMITS=Object.freeze({stepMs:5,maxPenetrationIn:.1,initialPenetrationIn:.005,
  contactDistanceIn:.02,skinIn:.01,solverIterations:12,ccdSubsteps:4,maxSurfaceAdvanceIn:.1,contactNaturalFrequency:1000});
export class CollisionWorld {
  static async create(settings,model,field=null) {
    await RAPIER.init();return new CollisionWorld(settings,model,field);
  }
  constructor(settings,model,field) {
    this.settings=settings;this.model=model;
    this.world=buildWorld(field??makeField(settings.preset,settings.fieldRotationDeg,settings.perimeter));
    const remove=[];this.world.forEachRigidBody(b=>{if(!BLOCKING_KINDS.has(b.userData?.kind))remove.push(b);});
    remove.forEach(b=>this.world.removeRigidBody(b)); // Floor/toggles never constrain this planar body.
    this.world.numSolverIterations=COLLISION_LIMITS.solverIterations;
    this.world.integrationParameters.maxCcdSubsteps=COLLISION_LIMITS.ccdSubsteps;
    this.world.integrationParameters.normalizedAllowedLinearError=.005*M;
    // Numerical stiffness: the default compliant contact slowly yields to a
    // velocity-controlled body. This is not a measured material spring constant.
    this.world.integrationParameters.contact_natural_frequency=COLLISION_LIMITS.contactNaturalFrequency;
    this.body=null;this.parts=[];this.active=new Map();this.events=[];this.sequence=0;this.time=0;
    this.maxPenetrationIn=0;this.heading=0;this.lastWrapped=0;this.physicsSteps=0;
    this.radiusIn=Math.max(...model.colliders.flatMap(c=>c.type==='box'?
      [Math.hypot(c.center[0],c.center[1])+Math.hypot(...c.size)/2]:
      c.vertices.filter((_,i)=>i%3===0).map((x,i)=>Math.hypot(x,c.vertices[i*3+1]))));
  }
  initialize(x,y,heading) {
    this.body=this.world.createRigidBody(RAPIER.RigidBodyDesc.dynamic()
      .setTranslation(x*M,(y+this.settings.routeOffsetY)*M,0).setRotation(yaw(heading))
      .enabledTranslations(true,true,false).enabledRotations(false,false,true)
      .setGravityScale(0).setCcdEnabled(true).setCanSleep(false));
    this.body.userData={id:'robot',kind:'robot'};
    this.parts=addRobotColliders(this.world,this.body,this.model);
    for(const {collider}of this.parts)collider.setContactSkin(COLLISION_LIMITS.skinIn*M);
    this.body.recomputeMassPropertiesFromColliders();
    this.heading=heading;this.lastWrapped=heading%360;
    this.world.propagateModifiedBodyPositionsToColliders();this.world.updateSceneQueries();
    for(const {part,collider}of this.parts) {
      let invalid;
      this.world.intersectionsWithShape(collider.translation(),collider.rotation(),collider.shape,other=>{
        const hit=collider.contactCollider(other,0);
        if(hit&&-hit.distance/M>COLLISION_LIMITS.initialPenetrationIn)invalid=other.parent()?.userData?.id;
        return !invalid;
      },undefined,undefined,undefined,this.body);
      if(invalid)throw Error(`Invalid starting overlap: ${part.id} with ${invalid}. Move the start pose; no relocation was applied.`);
    }
  }
  contacts() {
    const found=[];
    for(const {part,collider}of this.parts)this.world.contactPairsWith(collider,other=>{
      const obstacle=other.parent()?.userData;
      if(!BLOCKING_KINDS.has(obstacle?.kind))return;
      // Manifold distances describe the pre-solver state. Re-query CURRENT poses.
      const hit=collider.contactCollider(other,COLLISION_LIMITS.contactDistanceIn*M);
      if(hit)found.push({partId:part.id,obstacleId:obstacle.id,kind:obstacle.kind,
        penetrationIn:Math.max(0,-hit.distance/M)});
    });
    const unique=new Map();
    for(const c of found){const key=c.partId+'|'+c.obstacleId,old=unique.get(key);if(!old||c.penetrationIn>old.penetrationIn)unique.set(key,c);}
    return [...unique.values()].sort((a,b)=>(a.partId+'|'+a.obstacleId).localeCompare(b.partId+'|'+b.obstacleId));
  }
  recordContacts(contacts,t,line,motion) {
    const next=new Map();
    for(const c of contacts) {
      const key=c.partId+'|'+c.obstacleId,prior=this.active.get(key);
      const row={...c,startMs:prior?.startMs??t,startLine:prior?.startLine??line,
        maxPenetrationIn:Math.max(prior?.maxPenetrationIn??0,c.penetrationIn)};
      next.set(key,row);
      if(!prior)this.events.push({t,line,motion,type:'collision',state:'CONTACT_START',...row,
        text:`${c.partId} contacted ${c.obstacleId}`});
    }
    for(const [key,c]of this.active)if(!next.has(key))this.events.push({t,line,motion,type:'collision',state:'CONTACT_END',...c,
      durationMs:t-c.startMs,text:`${c.partId} left ${c.obstacleId}; max penetration ${c.maxPenetrationIn.toFixed(4)} in`});
    this.active=next;
  }
  step(r) {
    const {seq,t,dt,x,y,heading,dx,dy,dh,line,motion}=r;
    if(!Object.values(r).every(Number.isFinite)||seq!==this.sequence+1||t!==this.time||dt<=0||dt>5)
      throw Error('Invalid collision step sequence, time, or nonfinite input');
    if(!this.body)this.initialize(x,y,heading);
    const p=this.body.translation();
    if(Math.hypot(p.x/M-x,p.y/M-this.settings.routeOffsetY-y)>.002||Math.abs(this.heading-heading)>.002)
      throw Error('Host/physics pose mismatch; physical body cannot be teleported');
    // CCD alone can miss angular sweeps of thin compound shapes. Bound the
    // furthest shape's surface travel as well as time; never skip controller time.
    const substeps=Math.max(1,Math.ceil((Math.hypot(dx,dy)+Math.abs(dh)*RAD*this.radiusIn)/COLLISION_LIMITS.maxSurfaceAdvanceIn));
    const seconds=dt/1000,subseconds=seconds/substeps,angle=-dh*RAD/substeps;
    const co=Math.cos(angle),si=Math.sin(angle),contactUnion=new Map();let maxPenetrationIn=0;
    for(let i=0;i<substeps;i++){
      const origin=this.body.translation(),offset=this.body.worldCom(),cx=offset.x-origin.x,cy=offset.y-origin.y;
      // Rapier velocity is at COM, not the CAD/odometry origin. Compensate finite rotation.
      this.body.setLinvel({x:(dx*M/substeps+co*cx-si*cy-cx)/subseconds,y:(dy*M/substeps+si*cx+co*cy-cy)/subseconds,z:0},true);
      this.body.setAngvel({x:0,y:0,z:angle/subseconds},true);
      this.world.timestep=subseconds;this.world.step();++this.physicsSteps;
      const q=this.body.rotation(),wrapped=-2*Math.atan2(q.z,q.w)/RAD;
      let delta=(wrapped-this.lastWrapped)%360;if(delta>180)delta-=360;if(delta< -180)delta+=360;
      this.heading+=delta;this.lastWrapped=wrapped;
      const contacts=this.contacts();
      for(const c of contacts){const key=c.partId+'|'+c.obstacleId,prior=contactUnion.get(key);if(!prior||c.penetrationIn>prior.penetrationIn)contactUnion.set(key,c);}
      maxPenetrationIn=Math.max(maxPenetrationIn,...contacts.map(c=>c.penetrationIn));
      this.recordContacts(contacts,t+(i+1)*dt/substeps,line,motion);
      if(maxPenetrationIn>COLLISION_LIMITS.maxPenetrationIn)throw Error(`Collision solver exceeded 0.1-inch penetration: ${maxPenetrationIn.toFixed(4)} in`);
    }
    const after=this.body.translation(),contacts=[...contactUnion.values()];
    this.maxPenetrationIn=Math.max(this.maxPenetrationIn,maxPenetrationIn);
    this.sequence=seq;this.time=t+dt;
    return {seq,x:after.x/M,y:after.y/M-this.settings.routeOffsetY,heading:this.heading,
      vx:(after.x-p.x)/M/seconds,vy:(after.y-p.y)/M/seconds,omega:(this.heading-heading)/seconds,contacts,maxPenetrationIn};
  }
  finish(t,line=0) {
    for(const c of this.active.values())this.events.push({t,line,type:'collision',state:'CONTACT_AT_END',...c,
      durationMs:t-c.startMs,text:`${c.partId} still contacting ${c.obstacleId} when recording ended`});
  }
  dispose(){this.world.free();}
}
