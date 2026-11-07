// Current-frame queries only. No collision history, source-line log, or route response.
import RAPIER from '@dimforge/rapier3d-compat/rapier.es.js';
import {buildWorld,addObject,yaw} from '../physics.mjs';
const M=.0254;

export class RobotCollisionPreview {
  static async create(field,model){await RAPIER.init();return new RobotCollisionPreview(field,model);}
  constructor(field,model){
    this.world=buildWorld(field);
    this.body=this.world.createRigidBody(RAPIER.RigidBodyDesc.kinematicPositionBased());
    this.body.userData={id:'robot',kind:'robot'};
    this.parts=model.colliders.map(part=>{
      let desc;
      if(part.type==='box'){
        desc=RAPIER.ColliderDesc.cuboid(...part.size.map(v=>v*M/2));
        desc.setTranslation(...part.center.map(v=>v*M));
        if(part.rotation)desc.setRotation(part.rotation);
      }else if(part.type==='convex'){
        desc=RAPIER.ColliderDesc.convexHull(new Float32Array(part.vertices.map(v=>v*M)));
      }else throw Error(`Unsupported robot collider ${part.type}`);
      if(!desc)throw Error(`Degenerate robot collider ${part.id}`);
      const collider=this.world.createCollider(desc.setSensor(true),this.body);
      return {part,collider};
    });
    this.objects=field.objects.map(object=>{
      const item=addObject(this.world,object);
      item.body.setBodyType(RAPIER.RigidBodyType.KinematicPositionBased,true);
      return item;
    });
  }
  update(frame,states,objectIds,offsetY){
    this.body.setTranslation({x:frame.x*M,y:(frame.y+offsetY)*M,z:0},false);
    this.body.setRotation(yaw(frame.heading),false);
    const index=new Map(objectIds.map((id,i)=>[id,i])),absent=new Set();
    for(const {object,body}of this.objects){
      const state=states[index.get(object.id)];if(!state){absent.add(object.id);continue;}
      body.setTranslation({x:state[0]*M,y:state[1]*M,z:state[2]*M},false);
      body.setRotation({x:state[3],y:state[4],z:state[5],w:state[6]},false);
    }
    this.world.propagateModifiedBodyPositionsToColliders();this.world.updateSceneQueries();
    const held=new Set(frame.heldIds??[]),contacts=new Set();
    for(const {part,collider}of this.parts){
      this.world.intersectionsWithShape(collider.translation(),collider.rotation(),collider.shape,obstacle=>{
        const info=obstacle.parent()?.userData;
        if(info?.kind!=='floor'&&!held.has(info?.id)&&!absent.has(info?.id))contacts.add(part.id);
        return true;
      },undefined,undefined,undefined,this.body,
      obstacle=>obstacle.parent()?.userData?.kind!=='floor'&&!held.has(obstacle.parent()?.userData?.id)&&!absent.has(obstacle.parent()?.userData?.id));
    }
    return contacts; // Caller may highlight this frame; never attached to run/telemetry.
  }
  dispose(){this.world.free();}
}
