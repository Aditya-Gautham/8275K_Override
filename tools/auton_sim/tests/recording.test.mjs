import test from 'node:test';
import assert from 'node:assert/strict';
import {CanvasRecorder, recordingPlan, containRect, downloadableSize, supportedVideoType,
  MAX_VIDEO_BYTES, STOP_VIDEO_BYTES} from '../web/recording.mjs';

function fixture({throwStart=false}={}) {
  let now=0, ready=null, stops=0, trackStopped=0;
  class Recorder {
    static isTypeSupported(type){return type==='video/webm;codecs=vp8';}
    constructor(stream,options){this.options=options;this.mimeType=options.mimeType;this.state='inactive';}
    start(interval){if(throwStart)throw Error('codec unavailable');this.interval=interval;this.state='recording';}
    stop(){this.state='inactive';} // final dataavailable can follow stop(), as in a browser.
    data(size){this.ondataavailable({data:new Blob([new Uint8Array(size)],{type:this.mimeType})});}
  }
  const track={stop(){trackStopped++;}};
  const canvas={captureStream(fps){assert.equal(fps,30);return {getTracks:()=>[track]};}};
  const controller=new CanvasRecorder(canvas,{Recorder,now:()=>now,onReady:(blob,reason)=>ready={blob,reason},onStopping:()=>stops++});
  return {controller,track,get ready(){return ready;},get stops(){return stops;},get trackStopped(){return trackStopped;},advance:ms=>now+=ms};
}

test('bitrate adapts to full duration and playback speed with budget headroom',()=>{
  assert.equal(recordingPlan(34_000).bitrate,2_400_000);
  const slow=recordingPlan(180_000,.25),normal=recordingPlan(180_000);
  assert.equal(slow.seconds,720);assert.ok(slow.bitrate<normal.bitrate);
  assert.ok(slow.bitrate*(slow.seconds+5)/8<STOP_VIDEO_BYTES);
  for(const args of [[NaN,1],[1,0],[-1,1],[1,Infinity]])assert.throws(()=>recordingPlan(...args));
});
test('letterbox copies the full view without cropping or changing its aspect',()=>{
  assert.deepEqual(containRect(1280,720),{x:0,y:0,width:1280,height:720});
  assert.deepEqual(containRect(800,800),{x:280,y:0,width:720,height:720});
  assert.deepEqual(containRect(1920,720),{x:0,y:120,width:1280,height:480});
  assert.throws(()=>containRect(0,0));
});
test('download gate is strictly below decimal 20 MB including final chunk',()=>{
  assert.equal(downloadableSize(MAX_VIDEO_BYTES-1),true);
  for(const size of [0,-1,NaN,Infinity,MAX_VIDEO_BYTES,MAX_VIDEO_BYTES+1])assert.equal(downloadableSize(size),false);
});
test('MIME negotiation supports WebM and MP4 with unavailable fallback',()=>{
  assert.equal(supportedVideoType({isTypeSupported:t=>t==='video/mp4'}),'video/mp4');
  assert.equal(supportedVideoType({isTypeSupported:()=>false}),null);
  assert.equal(supportedVideoType(null),null);
});
test('stop waits for final encoder data before making the file available',()=>{
  const f=fixture(),r=f.controller;r.start(recordingPlan(10_000));
  assert.equal(r.recorder.interval,250);assert.equal(r.busy,true);
  r.recorder.data(20);f.advance(1200);r.stop('Reached route end');
  assert.equal(r.state,'finalizing');assert.equal(f.ready,null);
  r.recorder.data(10);r.recorder.onstop();
  assert.equal(r.state,'ready');assert.equal(f.ready.blob.size,30);
  assert.equal(f.ready.reason,'Reached route end');assert.equal(r.snapshot().elapsedMs,1200);
  assert.equal(f.stops,1);assert.equal(f.trackStopped,1);
});
test('size cutoff stops once with enough reserve and labels the partial clip',()=>{
  const f=fixture(),r=f.controller;r.start(recordingPlan(10_000));
  r.recorder.data(STOP_VIDEO_BYTES);r.stop();
  assert.equal(r.state,'finalizing');assert.equal(f.stops,1);
  r.recorder.data(1500);r.recorder.onstop();
  assert.equal(r.state,'ready');assert.match(f.ready.reason,/partial clip/);
  assert.ok(f.ready.blob.size<MAX_VIDEO_BYTES);
});
test('oversized delayed chunk cannot produce an oversize or binary-truncated download',()=>{
  const f=fixture(),r=f.controller;r.start(recordingPlan(10_000));
  r.recorder.data(MAX_VIDEO_BYTES);r.recorder.onstop();
  assert.equal(r.state,'error');assert.equal(f.ready,null);assert.match(r.message,/exceeded 20 MB/);
});
test('empty output, encoder failure and unsupported recording offer no file',()=>{
  const empty=fixture();empty.controller.start(recordingPlan(1000));empty.controller.stop();empty.controller.recorder.onstop();
  assert.equal(empty.controller.state,'error');assert.equal(empty.ready,null);
  const f=fixture();f.controller.start(recordingPlan(1000));f.controller.recorder.data(10);
  f.controller.recorder.onerror({error:Error('lost encoder')});f.controller.recorder.onstop();
  assert.equal(f.ready,null);assert.equal(f.controller.state,'error');
  const fail=fixture({throwStart:true});assert.equal(fail.controller.start(recordingPlan(1000)),false);assert.equal(fail.trackStopped,1);
  const unavailable=new CanvasRecorder({}, {Recorder:null});
  assert.equal(unavailable.start(recordingPlan(1000)),false);assert.match(unavailable.message,/Chrome or Edge/);
});
test('new recordings clear chunks, prevent double start, and release ended streams',()=>{
  const f=fixture(),r=f.controller;r.start(recordingPlan(1000));
  const original=r.recorder;assert.equal(r.start(recordingPlan(1000)),false);assert.equal(r.recorder,original);
  r.recorder.data(40);f.track.onended();r.recorder.onstop();assert.equal(f.ready.blob.size,40);
  r.start(recordingPlan(1000));assert.equal(r.bytes,0);assert.equal(r.chunks.length,0);
  r.recorder.data(12);r.stop();r.recorder.onstop();assert.equal(f.ready.blob.size,12);
});
