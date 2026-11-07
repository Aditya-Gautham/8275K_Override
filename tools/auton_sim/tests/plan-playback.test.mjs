import test from 'node:test';
import assert from 'node:assert/strict';
import {frameAt,planPoint,noseVector} from '../web/plan-playback.mjs';

test('2D replay selects recorded frames without changing timestamps or interpolating physics',()=>{
  const frames=[{t:0},{t:5},{t:12},{t:20}],before=JSON.stringify(frames);
  for(const [time,index]of [[-1,0],[0,0],[4,0],[5,1],[10,1],[12,2],[19,2],[20,3],[100,3]])assert.equal(frameAt(frames,time),index);
  assert.equal(JSON.stringify(frames),before);
});
test('top view preserves +X right, +Y up and an equal inch scale on both axes',()=>{
  const origin=planPoint(0,0,900,600,150),right=planPoint(24,0,900,600,150),up=planPoint(0,24,900,600,150);
  assert.ok(right.x>origin.x);assert.ok(up.y<origin.y);
  assert.equal(right.x-origin.x,origin.y-up.y);
  const focused=planPoint(17,-30,900,600,48,{x:17,y:-30});
  assert.equal(focused.x,origin.x);assert.equal(focused.y,origin.y);
});
test('nose marker follows clockwise heading convention at cardinal and wrapped headings',()=>{
  for(const [a,x,y]of [[0,0,1],[90,1,0],[180,0,-1],[270,-1,0],[450,1,0]]){
    const v=noseVector(a);assert.ok(Math.abs(v.x-x)<1e-10);assert.ok(Math.abs(v.y-y)<1e-10);
  }
});
