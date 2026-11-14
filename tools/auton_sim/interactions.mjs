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

// Explicit rehearsal intent from the existing "Knock over top cup" comment.
// Match executed OPEN -> driveStraight -> CLOSE -> reverse point move -> OPEN,
// not source line numbers or every close near a goal. This is NOT collision proof.
export function cupKnockoverSequences(trace) {
  const lines=(trace.source??'').split('\n');
  const commands=trace.events.filter(e=>e.type==='claw'&&['OPEN','CLOSED'].includes(e.state));
  const sequences=[];
  const failed=m=>['TIMEOUT','CANCELLED','EXECUTION_FAULT','SENSOR_FAULT','SKIPPED'].includes(m.exit);
  for(let i=0;i<trace.motions.length;i++) {
    const away=trace.motions[i],ram=trace.motions[i+1];
    if(!/^\s*chassis\.driveStraight\s*\(/.test(lines[away.line-1]??'') ||
       !/\/\/\s*Knock over top cup\b/i.test(lines[away.line-2]??''))continue;
    const index=commands.findLastIndex(c=>c.t<=away.start);
    const release=commands[index],close=commands[index+1],finish=commands[index+2];
    if(release?.state!=='OPEN'||close?.state!=='CLOSED'||!ram||ram.kind!=='POINT'||ram.forwards!==false||
       close.t<away.end||close.t>ram.start)continue;
    const completed=finish?.state==='OPEN'&&finish.t>=ram.end&&
      finish.t<=(trace.motions[i+2]?.start??Infinity)&&!failed(away)&&!failed(ram);
    sequences.push({release,close,finish:completed?finish:null});
  }
  return sequences;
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
