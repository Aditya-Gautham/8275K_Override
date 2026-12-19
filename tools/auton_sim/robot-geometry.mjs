// Shared by offline collision response and the read-only browser preview.
import RAPIER from '@dimforge/rapier3d-compat/rapier.es.js';
export const METERS_PER_INCH=.0254;
export const BLOCKING_KINDS=new Set(['wall','goal','loader']);
// Project actual proxy vertices, not a circular robot radius. No mid-run snapping.
export function wallFit(model, seed, inside, offsetY) {
  const a=seed.heading*Math.PI/180, c=Math.cos(a), s=Math.sin(a);
  let left=Infinity, right=-Infinity, bottom=Infinity, top=-Infinity;
  function visit(x,y) {
    const u=seed.x+c*x+s*y, v=seed.y+offsetY-s*x+c*y;
    left=Math.min(left,u);right=Math.max(right,u);
    bottom=Math.min(bottom,v);top=Math.max(top,v);
  }
  for(const part of model.colliders) {
    if(part.type==='box') {
      if(part.rotation) return null; // Rotated boxes require a separate local projection.
      for(const i of [-.5,.5])for(const j of [-.5,.5])
        visit(part.center[0]+i*part.size[0],part.center[1]+j*part.size[1]);
    } else for(let i=0;i<part.vertices.length;i+=3)visit(part.vertices[i],part.vertices[i+1]);
  }
  const limit=inside/2-.03;
  const dx=Math.max(0,-limit-left)+Math.min(0,limit-right);
  const dy=Math.max(0,-limit-bottom)+Math.min(0,limit-top);
  // An incorrect field origin must fail visibly rather than relocate the route.
  return Math.hypot(dx,dy)<=6 ? {dx,dy} : null;
}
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
