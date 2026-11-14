// Shared by offline collision response and the read-only browser preview.
import RAPIER from '@dimforge/rapier3d-compat/rapier.es.js';
export const METERS_PER_INCH=.0254;
export const BLOCKING_KINDS=new Set(['wall','goal','loader']);
export function addRobotColliders(world,body,model,{sensor=false}={}) {
  if(model.units!=='inches'||!model.colliders?.length)throw Error('Invalid robot collision model');
  return model.colliders.map(part=>{
    let desc;
    if(part.type==='box') {
      desc=RAPIER.ColliderDesc.cuboid(...part.size.map(v=>v*METERS_PER_INCH/2));
      desc.setTranslation(...part.center.map(v=>v*METERS_PER_INCH));
      if(part.rotation)desc.setRotation(part.rotation);
    } else if(part.type==='convex') {
      desc=RAPIER.ColliderDesc.convexHull(new Float32Array(part.vertices.map(v=>v*METERS_PER_INCH)));
    } else throw Error(`Unsupported robot collider ${part.type}`);
    if(!desc)throw Error(`Degenerate robot collider ${part.id}`);
    return {part,collider:world.createCollider(desc.setSensor(sensor).setFriction(.55)
      .setRestitution(0).setRestitutionCombineRule(RAPIER.CoefficientCombineRule.Min),body)};
  });
}
