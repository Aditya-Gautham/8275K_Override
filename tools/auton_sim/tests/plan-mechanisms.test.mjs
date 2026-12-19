import test from 'node:test';
import assert from 'node:assert/strict';
import {drawPlanRobot} from '../web/plan-playback.mjs';
import {mechanismPlayback, rig, jawPath, jawPoint} from '../web/mechanism-pose.mjs';

test('2D lift, claw and toggle silhouettes follow the recorded clock across seeks',()=>{
  const frames=[0,70,240].map((t,i)=>({t,height:6+i*8,heading:90,clawClosed:false,togglesDown:true}));
  const pose=mechanismPlayback({frames,config:{initialClawClosed:true,bottomHeightIn:6}});
  function draw(i){
    let path;
    const strokes=[];
    const ctx={
      save(){},restore(){},translate(){},rotate(a){assert.equal(a,Math.PI/2);},scale(x,y){assert.equal(x,-y);},
      fillRect(){},strokeRect(){},fill(){},closePath(){},beginPath(){path=[];},
      moveTo(x,y){path.push([x,y]);},lineTo(x,y){path.push([x,y]);},stroke(){strokes.push(path);}
    };
    drawPlanRobot(ctx,{x:10,y:20,scale:4},frames[i],pose(i),16);
    for(const side of [-1,1]){
      const jaw=strokes.find(p=>p[0][0]===side*rig.jawPivotX && p.length===jawPath.length);
      assert.deepEqual(jaw,jawPath.map(p=>jawPoint(side,pose(i).jawAngle,p)));
    }
    const carriage=strokes.find(p=>p[0][0]===-rig.railX && p.at(-1)[0]===rig.railX);
    return {height:carriage[0][1],reach:Math.max(...strokes.flat().map(([,y])=>y))};
  }
  const end=draw(2),start=draw(0),mid=draw(1);
  assert.ok(start.height<mid.height && mid.height<end.height);
  assert.ok(start.reach<mid.reach && mid.reach<end.reach);
  assert.deepEqual(draw(2),end);
});
