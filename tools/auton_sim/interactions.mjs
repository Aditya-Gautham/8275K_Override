// Assisted route illustration, NOT a reach/contact model or competition scorer.
const distance=(a,b)=>Math.hypot(a.x-b.x,a.y-b.y);
const byDistance=(point,position)=> (a,b)=>distance(position(a),point)-distance(position(b),point)||a.id.localeCompare(b.id);

export function nearestPickup(objects,position,grip,unavailable=new Set()) {
  const available=objects.filter(o=>!unavailable.has(o.id));
  const pins=available.filter(o=>o.kind==='pin'),cups=available.filter(o=>o.kind==='cup');
  const pairs=[];
  for(const pin of pins) {
    // Explicit cluster membership avoids pairing unrelated pieces across the field.
    const candidates=cups.filter(c=>pin.comboGroup ? c.comboGroup===pin.comboGroup :
      !c.comboGroup && distance(position(pin),position(c))<=6.5);
    candidates.sort(byDistance(position(pin),position));
    if(candidates.length) pairs.push({id:pin.id,pin,cup:candidates[0]});
  }
  pairs.sort(byDistance(grip,p=>position(p.pin)));
  const selected=pairs[0];
  if(selected)return {objects:[selected.pin,selected.cup],distanceIn:distance(position(selected.pin),grip)};
  // Single pins remain usable (e.g. preload/sandbox); never fabricate a cup.
  pins.sort(byDistance(grip,position));
  return pins.length ? {objects:[pins[0]],distanceIn:distance(position(pins[0]),grip)} : null;
}

export function nearestGoal(goals,point,radius=Infinity) {
  const ordered=goals.slice().sort(byDistance(point,g=>g));
  const goal=ordered[0];
  return goal && distance(goal,point)<=radius ? {goal,distanceIn:distance(goal,point)} : null;
}

// Unlimited operator supply is an explicit rehearsal assumption. Only a nearby
// loader can supply a combo; this does not replace field pickups elsewhere.
export function matchloadCombo(loader,serial,d,suppliedAtMs=0){
  const group=`MATCHLOAD-${loader.id}-${serial}`,pinZ=d.loaderExitHeight+d.pinHeight/2;
  return ['pin','cup'].map((kind,i)=>({id:`${group}-${kind.toUpperCase()}`,kind,
    x:loader.x,y:loader.y,z:pinZ+i*d.cupHeight/2,color:kind==='pin'?loader.color:'neutral',
    heading:0,tilt:0,comboGroup:group,sourceLoaderId:loader.id,humanFed:true,suppliedAtMs,
    evidence:'Simulated off-field human feed; instant replenishment and combo seating assumed'}));
}
