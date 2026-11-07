// Video evidence only. No controller commands, timeout edits, or calibration writes.
export const SCHEMA = '8275k-real-playback-v1';
export const OUTCOMES = ['unknown', 'good', 'timeout', 'fault'];
const finite = Number.isFinite;
export function snapshot(run) {
  if (!run?.motions?.length) throw Error('Simulate a route with motions first.');
  return {routine: run.routine, sourceSha256: run.sourceSha256, buildHash: run.buildHash,
    complete: !!run.complete, settings: run.settings,
    motions: run.motions.map(m => ({id:m.id, line:m.line, kind:m.kind, target:m.target,
      forwards:m.forwards??null, lockedSide:m.lockedSide??null, pidSelector:m.pidSelector??null,
      start:m.start, end:m.end, exit:m.exit, timeoutMs:m.timeoutMs}))};
}
export function sameRun(a,b) { return JSON.stringify(a) === JSON.stringify(b); }
export function newSession(sim) {
  return {schema:SCHEMA, sim, video:null, labels:sim.motions.map(() => ({start:null,end:null,outcome:'unknown',skipped:false}))};
}
export function hasLabels(s) { return s.labels.some(l => l.start!==null || l.end!==null || l.skipped || l.outcome!=='unknown'); }
export function sameVideo(a,b) { return !!a && !!b && ['name','size','lastModified'].every(k=>a[k]===b[k]); }
export function validateSession(value) {
  const s=structuredClone(value), sim=s?.sim;
  if(s?.schema!==SCHEMA || !sim || typeof sim.routine!=='string' || typeof sim.sourceSha256!=='string' ||
     typeof sim.buildHash!=='string' || !Array.isArray(sim.motions) || !sim.motions.length || sim.motions.length>256 ||
     !Array.isArray(s.labels) || s.labels.length!==sim.motions.length) throw Error('Not a valid Real Playback labels file.');
  const ids=new Set(); let lastSimEnd=-Infinity;
  for(const m of sim.motions) {
    if(!Number.isInteger(m.id)||ids.has(m.id)||!['POINT','TURN','SWING','POSE'].includes(m.kind)||
       !Array.isArray(m.target)||m.target.length!==3||!m.target.every(finite)||
       !finite(m.start)||!finite(m.end)||m.start<lastSimEnd||m.start<0||m.end<m.start||
       !finite(m.timeoutMs)||m.timeoutMs<=0) throw Error('Invalid simulator motion series.');
    ids.add(m.id);lastSimEnd=m.end;
  }
  if(s.video!==null && (typeof s.video?.name!=='string'||!finite(s.video.size)||s.video.size<0||
      !finite(s.video.lastModified)||!finite(s.video.duration)||s.video.duration<=0)) throw Error('Invalid video metadata.');
  let previous=-Infinity;
  for(const l of s.labels) {
    if(!l||!OUTCOMES.includes(l.outcome)||typeof l.skipped!=='boolean') throw Error('Invalid motion label.');
    if(l.skipped && (l.start!==null||l.end!==null)) throw Error('A skipped motion cannot also have timestamps.');
    for(const t of [l.start,l.end]) if(t!==null && (!finite(t)||t<0||!s.video||t>s.video.duration))
      throw Error('Marks must be inside the loaded video.');
    if(l.end!==null && (l.start===null||l.end<=l.start)) throw Error('End must be after Start.');
    if(l.start!==null && l.start<previous) throw Error('This mark overlaps an earlier move.');
    if(l.start!==null) previous=l.end??l.start;
  }
  return s;
}
export function editLabel(session,index,patch) {
  if(!Number.isInteger(index)||index<0||index>=session.labels.length) throw Error('Choose a move first.');
  const next=structuredClone(session);Object.assign(next.labels[index],patch);
  return validateSession(next);
}
export function title(m) {
  const n=x=>Number(x).toFixed(1);
  if(m.kind==='TURN') return `Turn · ${n(m.target[2])}°`;
  if(m.kind==='SWING') return `Swing · ${m.lockedSide===0?'left':'right'} locked · ${n(m.target[2])}°`;
  return `${m.kind==='POSE'?'Pose':'Move'} · (${n(m.target[0])}, ${n(m.target[1])})${m.forwards===false?' · reverse':''}`;
}
export function comparison(m,l) {
  const sim=(m.end-m.start)/1000, real=l.start!==null&&l.end!==null?l.end-l.start:null;
  return {sim,real,delta:real===null?null:real-sim};
}
export function csv(s) {
  const rows=[['move','label','source_line','video_start_s','video_end_s','real_s','sim_s','real_minus_sim_s',
    'configured_timeout_s','sim_exit','observed_outcome','not_visible','video','source_sha256','build_hash']];
  s.sim.motions.forEach((m,i)=>{const l=s.labels[i],c=comparison(m,l);
    rows.push([m.id,title(m),m.line,l.start,l.end,c.real,c.sim,c.delta,m.timeoutMs/1000,m.exit,l.outcome,l.skipped,
      s.video?.name??'',s.sim.sourceSha256,s.sim.buildHash]);});
  // Quote every field and neutralize spreadsheet formulas in user-supplied names.
  return rows.map(row=>row.map(x=>{let v=x===null||x===undefined?'':typeof x==='number'?String(Math.round(x*1e6)/1e6):String(x);
    if(typeof x==='string'&&/^[=+\-@\t\r]/.test(v))v="'"+v;
    return '"'+v.replaceAll('"','""')+'"';}).join(',')).join('\r\n')+'\r\n';
}
