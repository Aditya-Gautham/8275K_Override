import {dimensions} from './field.mjs';
// Assisted route illustration, NOT a contact solver or competition scorer.
const distance=(a,b)=>Math.hypot(a.x-b.x,a.y-b.y);
const finitePoint=p=>p&&Number.isFinite(p.x)&&Number.isFinite(p.y)&&Number.isFinite(p.z);
const byDistance=(point,position)=> (a,b)=>distance(position(a),point)-distance(position(b),point)||a.id.localeCompare(b.id);

// Only a complete, still-nested upright assembly (or an unpaired upright
// pin such as the sandbox fixture) is eligible. Never recruit a side cup or
// one of the loose, horizontal cross pins to complete a missing piece.
export function nearestPickup(objects,position,grip,unavailable=new Set(),settings={}) {
  if(!finitePoint(grip))return null;
  const radius=settings.captureRadius??2,halfHeight=settings.captureHalfHeight??2;
  const available=objects.filter(o=>!unavailable.has(o.id)&&!o.preScored&&!o.sourceLoaderId&&!o.tilt);
  const cups=new Map(available.filter(o=>o.kind==='cup'&&o.comboGroup).map(o=>[o.comboGroup,o]));
  const candidates=[];
  for(const pin of available) {
    if(pin.kind!=='pin')continue;
    const cup=cups.get(pin.comboGroup);
    if(pin.comboGroup&&!cup)continue;
    const base=position(cup??pin);
    if(!finitePoint(base)||Math.abs(base.z-grip.z)>halfHeight)continue;
    const distanceIn=distance(base,grip);
    // The assisted radius reaches the rim, not the center of a point mass.
    if(distanceIn>radius+dimensions.cupEndDiameter/2)continue;
    if(cup){
      const top=position(pin);
      if(!finitePoint(top)||distance(base,top)>dimensions.cupWaistDiameter/2||
         Math.abs(top.z-base.z-dimensions.comboPitch)>.75)continue;
      // A jaw centered on an empty neighbor cannot reach through it to
      // acquire the middle pair, even if both rims are in the window.
      if(available.some(o=>{
        if(o.besideGroup!==cup.comboGroup)return false;
        const side=position(o);
        return finitePoint(side)&&Math.abs(side.z-grip.z)<=halfHeight&&distance(side,grip)<distanceIn;
      }))continue;
    }
    candidates.push({objects:cup?[cup,pin]:[pin],distanceIn});
  }
  candidates.sort((a,b)=>a.distanceIn-b.distanceIn||a.objects[0].id.localeCompare(b.objects[0].id));
  return candidates[0]??null;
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

// IDs are allocated when the run is prepared, never on the close event.
// First matchload of the run is a single pin. Later loads are cup-first.
export function matchloadCombo(loader,serial,d){
  const group=`MATCHLOAD-${loader.id}-${serial}`;
  const order=serial===1?['pin']:['cup','pin'];
  return order.map((kind,i)=>({id:`${group}-${kind.toUpperCase()}`,kind,
    x:loader.x,y:loader.y,z:d.pinHeight/2+i*d.comboPitch,color:kind==='pin'?loader.color:'neutral',
    heading:0,tilt:0,comboGroup:group,sourceLoaderId:loader.id,humanFed:true,
    evidence:'Staged matchload; operator timing and seating are illustrative'}));
}

// Replay a latched intake into a loader as a reach window, not an instant
// grasp at the original motor-command timestamp. This is a playback pass:
// neither a capture nor a miss changes the C++ route or its synthetic current.
export function dockIntakePlayback(trace,field,grasp){
  const actions=trace.events.filter(e=>e.type==='claw'||e.type==='claw-stop');
  const {captureRadius=2,captureHalfHeight=2}=trace.settings;
  const commands=[],misses=[];
  for(const [i,command] of actions.entries()){
    if(command.type!=='claw'||!['OPEN','CLOSED'].includes(command.state))continue;
    const next=actions[i+1]?.t??Infinity;
    const motionIndex=command.intent==='INTAKE'?trace.motions.findIndex(m=>
      m.start>=command.t&&(m.end>command.t||m.kind==='DOCK')):-1;
    const dock=trace.motions[motionIndex];
    if(dock?.kind!=='DOCK'){
      commands.push(command);
      continue;
    }
    if(dock.exit!=='EARLY_EXIT'||next<=dock.start)continue; // No capture on a failed or cancelled approach.
    const end=trace.motions[motionIndex+1]?.start??trace.events.find(e=>e.type==='route-end')?.t??dock.end;
    let closest=Infinity,hit;
    for(const frame of trace.frames){
      if(frame.t<dock.start)continue;
      if(frame.t>end||frame.t>=next)break;
      const grip=grasp(frame);
      if(Math.abs(grip.z-field.dimensions.pinHeight/2)>captureHalfHeight)continue;
      const loader=nearestGoal(field.loaders,grip);
      if(!loader)continue;
      closest=Math.min(closest,loader.distanceIn);
      if(loader.distanceIn<=captureRadius){hit=frame;break;}
    }
    if(hit)commands.push({...command,t:hit.t,line:dock.line,dockCapture:true});
    else misses.push({t:dock.end,line:dock.line,code:'MATCHLOAD_REACH',
      text:Number.isFinite(closest)?
        `P10 reached its simulated range band, but grip stayed ${closest.toFixed(2)} in from the loader (reach ${captureRadius.toFixed(2)} in). No piece collected.`:
        field.loaders.length?
          'P10 reached its simulated range band, but the grip was not at pickup height. No piece collected.':
          'P10 reached its simulated range band, but there is no loader in this field preset. No piece collected.'});
  }
  return {commands,misses};
}

// Schedule at most one feed per open-to-close visit to a reachable loader.
// The next unit enters the chute only after the departing grip is clear.
export function loaderInventory(field,frames,commands,grasp,settings,initiallyClosed){
  const visits=[];
  const radius=settings.captureRadius??2,halfHeight=settings.captureHalfHeight??2;
  let cursor=0,closed=initiallyClosed;
  for(let i=0;i<frames.length;i++){
    const f=frames[i];
    const record=(next,captureWhileIntaking=false)=>{
      if(next===closed&&!captureWhileIntaking)return;
      closed=next;
      if(!closed)return;
      const grip=grasp(f);
      if(Math.abs(grip.z-field.dimensions.pinHeight/2)>halfHeight)return;
      const near=nearestGoal(field.loaders,grip,radius);
      if(!near)return;
      const previous=visits.at(-1);
      let start=0;
      if(previous){
        start=previous.index+1;
        while(start<i&&distance(grasp(frames[start]),previous.loader)<=radius+field.dimensions.pinFlangeDiameter)start++;
        if(start>=i)return; // Re-closing over the same stock is not a new feed.
      }
      const objects=matchloadCombo(near.goal,visits.length+1,field.dimensions);
      visits.push({loader:near.goal,index:i,objects,start,
        readyAt:previous?Math.min(f.t,frames[start].t+300):frames[0].t});
    };
    if(commands.length){
      while(cursor<commands.length&&commands[cursor].t<=f.t){
        const command=commands[cursor++];
        record(command.state==='CLOSED',command.dockCapture===true);
      }
    }else record(f.clawClosed);
  }
  return visits;
}
