// The body trace is authoritative. Odometry resets and target waypoints are
// not trajectory samples. Coalesce only exact repeats, keeping each turn intact.
export function routeData(frames, offset=0) {
  const points=[], ends=[];
  for (const f of frames) {
    const last=points.at(-1);
    if (!last || last[0]!==f.x || last[1]!==f.y+offset) points.push([f.x,f.y+offset]);
    ends.push(points.length-1);
  }
  return {points,ends};
}

// A tire, rail and several aligner parts can all touch the same obstacle in
// one impact. Group for navigation only; preserve every contact in the export.
export function contactEpisodes(frames) {
  const rows=[], recent=new Map();
  for (const f of frames) for (const c of f.contacts??[]) {
    const id=c.obstacleId;
    let row=recent.get(id);
    if (!row || f.t-row.end>100) {
      row={t:f.t,end:f.t,id}; rows.push(row); recent.set(id,row);
    }
    row.end=f.t;
  }
  return rows;
}

// Nominal tile seams and line centers from references/TapeLineSpecs.png.
// White diagonals, double autonomous line and four L-shaped load zones.
export function tapeLines(field) {
  if(field.goals.length<2)return [];
  const lines=[],half=field.dimensions.inside/2;
  function segment(x,y,u,v,width=.85,color='#e6e9e7'){
    lines.push({x,y,u,v,width,color});
  }
  for(const sx of [-1,1])for(const sy of [-1,1]){
    segment(24*sx,0,0,24*sy);
    if(sx===sy)segment(12*sx,12*sy,59*sx,59*sy);
    else for(const d of [-.84,.84])segment(12*sx+d,12*sy+d,59*sx+d,59*sy+d);
    const team=sx<0?'#d72139':'#008aca';
    segment(59*sx,47*sy,half*sx,47*sy,1,team);
    segment(59*sx,46.5*sy,59*sx,half*sy,1,team);
  }
  const angle=(field.rotationDeg??0)*Math.PI/180,c=Math.cos(angle),s=Math.sin(angle);
  const rotate=(x,y)=>[x*c-y*s,x*s+y*c];
  return lines.map(({x,y,u,v,...style})=>{
    const [a,b]=rotate(x,y),[p,q]=rotate(u,v);
    return {x:a,y:b,u:p,v:q,...style};
  });
}
