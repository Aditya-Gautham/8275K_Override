// Filter the display only; preserve the full warning list in exported runs.
export function timeoutWarnings(warnings) {
  return warnings.filter(warning => warning.code === 'CONTACT_TIMEOUT' ||
    (warning.code === 'MOTION' && /\bTIMEOUT\b/.test(warning.text)) ||
    (warning.code === 'SOURCE' && /\btimed[ -]out\b/i.test(warning.text)))
    .sort((a, b) => a.t - b.t);
}

// The source/solver can fail before the first motion. Never label that a clean run.
export function playbackIssues(run) {
  const rows=new Set();
  const timeouts=timeoutWarnings(run.warnings);
  for(const w of timeouts) {
    const companion=other=>other.line===w.line && other.t===w.t;
    const contact=timeouts.find(other=>other.code==='CONTACT_TIMEOUT' && companion(other));
    if(contact && w.code==='MOTION')continue;
    if(w.code==='CONTACT_TIMEOUT') {
      const motion=timeouts.find(other=>other.code==='MOTION' && companion(other));
      if(motion) {
        rows.add({...w,text:motion.text.split(';')[0]+'. '+w.text});
        continue;
      }
    }
    rows.add(w);
  }
  for(const warning of run.warnings) {
    if(warning.code==='SOURCE'||warning.code==='DURATION'||warning.code==='EMPTY_GRAB'||warning.code==='MATCHLOAD_REACH'||
       (warning.code==='MOTION' && /FAULT|CANCELLED/.test(warning.text)))rows.add(warning);
  }
  if(!run.complete && ![...rows].some(w=>w.code==='SOURCE')) {
    rows.add({t:run.frames.at(-1).t,code:'INCOMPLETE',text:'Simulation stopped before route completion.'});
  }
  return [...rows].sort((a,b)=>a.t-b.t);
}
