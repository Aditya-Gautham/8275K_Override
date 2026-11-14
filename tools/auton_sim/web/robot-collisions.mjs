// Current-frame queries only. No collision history, source-line log, or route response.
import RAPIER from '@dimforge/rapier3d-compat/rapier.es.js';
import {buildWorld,addObject,yaw} from '../physics.mjs';
import {addRobotColliders} from '../robot-geometry.mjs';
const M=.0254;

export class RobotCollisionPreview {
  static async create(field,model){await RAPIER.init();return new RobotCollisionPreview(field,model);}
  constructor(field,model){
    this.world=buildWorld(field);
    this.body=this.world.createRigidBody(RAPIER.RigidBodyDesc.kinematicPositionBased());
    this.body.userData={id:'robot',kind:'robot'};
    this.parts=addRobotColliders(this.world,this.body,model,{sensor:true});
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
    const held=new Set(frame.heldIds??[]),contacts=new Set();this.nonblockingContacts=new Set();
    for(const {part,collider}of this.parts){
      this.world.intersectionsWithShape(collider.translation(),collider.rotation(),collider.shape,obstacle=>{
        const info=obstacle.parent()?.userData;
        if(info?.kind!=='floor'&&!held.has(info?.id)&&!absent.has(info?.id)) {
          contacts.add(part.id);
          if(['toggle','pin','cup'].includes(info?.kind))this.nonblockingContacts.add(part.id);
        }
        return true;
      },undefined,undefined,undefined,this.body,
      obstacle=>obstacle.parent()?.userData?.kind!=='floor'&&!held.has(obstacle.parent()?.userData?.id)&&!absent.has(obstacle.parent()?.userData?.id));
    }
    return contacts; // Caller may highlight this frame; never attached to run/telemetry.
  }
  dispose(){this.world.free();}
}
