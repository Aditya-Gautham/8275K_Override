import {mechanismPlayback} from './mechanism-pose.mjs';
import {clearanceBoxes} from './mechanism-clearance.mjs';
import {RobotCollisionPreview} from './robot-collisions.mjs';

// Scan every recorded sample, not just those selected by requestAnimationFrame.
// An unstepped query world keeps playback and subsequent simulations independent.
export async function scanClearance(run, {signal, onProgress=()=>{}}={}){
  const sample=mechanismPlayback(run);
  const preview=await RobotCollisionPreview.create(run.field,null);
  const open=new Map(),events=[];
  let yielded=performance.now();
  try{
    for(let i=0;i<run.frames.length;i++){
      if(signal?.aborted)return null;
      const frame=run.frames[i];
      preview.update(frame,run.objectStates[i],run.objectIds,run.settings.routeOffsetY,clearanceBoxes(sample(i)));
      for(const key of open.keys())if(!preview.upperPairs.has(key))open.delete(key);
      for(const pair of preview.upperPairs){
        if(!open.has(pair)){
          const event={pair,index:i,t:frame.t,end:frame.t};
          events.push(event);open.set(pair,event);
        }else open.get(pair).end=frame.t;
      }
      if(performance.now()-yielded>9){
        onProgress((i+1)/run.frames.length);
        await new Promise(resolve=>setTimeout(resolve,0));
        yielded=performance.now();
      }
    }
    return events;
  }finally{preview.dispose();}
}
