// Inch geometry shared by rendering and the deliberately simplified colliders.
// Official source dimensions: VEX Override Appendix A v2.1. Molded ribs and
// fillets are visual approximations, not a tessellation of the VEX STEP file.
export const pinProfile=[[-3.25,.70],[-2.61,.70],[-.32,1.175],[-.16,1.58],[.16,1.58],[.44,1.175],[2.61,.70],[3.25,.70]];
export const cupProfile=[[-3.24,1.58],[-3.16,1.58],[-2.88,1.42],[-.40,1.16],[.40,1.16],[2.88,1.42],[3.16,1.58],[3.24,1.58]];
// Top-view goal: 5.61 in across flats, R3.22 rounded corners. Intersect a
// circle and a square; the 3.49 in top is its scaled counterpart.
export function goalRadius(halfWidth,angle) {
  return Math.min(halfWidth*3.22/2.805,halfWidth/Math.max(Math.abs(Math.cos(angle)),Math.abs(Math.sin(angle))));
}
export function goalProfile(height) {
  const base=height-3.25;
  return [[base,2.805],[base+.39,2.805],[base+.39,2.65],[height-.08,1.745],[height,1.745]];
}
// Closed shell, open central bore. Each layer is ringed with matching vertices.
export function shellData(levels,innerRadius,outerRadius=(_,r)=>r,segments=64) {
  const positions=[],indices=[];
  for(const [z,r] of levels)for(const outer of [true,false])for(let i=0;i<segments;i++) {
    const a=i*2*Math.PI/segments,rr=outer?outerRadius(a,r,z):innerRadius(z,r,a);
    positions.push(rr*Math.cos(a),rr*Math.sin(a),z);
  }
  const v=(j,inner,i)=>(j*2+inner)*segments+(i+segments)%segments;
  const quad=(a,b,c,d)=>indices.push(a,b,c,a,c,d);
  for(let j=0;j<levels.length-1;j++)for(let i=0;i<segments;i++) {
    quad(v(j,0,i),v(j,0,i+1),v(j+1,0,i+1),v(j+1,0,i));
    quad(v(j,1,i+1),v(j,1,i),v(j+1,1,i),v(j+1,1,i+1));
  }
  for(let i=0;i<segments;i++) {
    quad(v(0,1,i),v(0,1,i+1),v(0,0,i+1),v(0,0,i));
    const j=levels.length-1;
    quad(v(j,0,i),v(j,0,i+1),v(j,1,i+1),v(j,1,i));
  }
  return {positions,indices};
}
