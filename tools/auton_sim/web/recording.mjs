// Browser-only canvas recording. No webcam, microphone, screen permission or server upload.
export const MAX_VIDEO_BYTES = 20_000_000; // Decimal MB; strictly less than 20 MB.
export const STOP_VIDEO_BYTES = 17_500_000; // Reserve room for delayed chunks and container finalization.
export const VIDEO_WIDTH = 1280, VIDEO_HEIGHT = 720, VIDEO_FPS = 30;

export function recordingPlan(durationMs, speed = 1) {
  if (!Number.isFinite(durationMs) || durationMs < 0 || !Number.isFinite(speed) || speed <= 0)
    throw new Error('Invalid playback duration or speed.');
  const seconds = Math.max(1, durationMs / 1000 / speed);
  // Bitrate is a browser hint, not a size guarantee. Leave 20% headroom, plus 5 s.
  const bitrate = Math.max(64_000, Math.min(2_400_000,
    Math.floor(STOP_VIDEO_BYTES * 8 * .8 / (seconds + 5))));
  return {seconds, bitrate, width: VIDEO_WIDTH, height: VIDEO_HEIGHT, fps: VIDEO_FPS};
}

export function containRect(sourceWidth, sourceHeight, width = VIDEO_WIDTH, height = VIDEO_HEIGHT) {
  if (!(sourceWidth > 0 && sourceHeight > 0)) throw new Error('The 3D view has no size.');
  const scale = Math.min(width / sourceWidth, height / sourceHeight);
  return {x: (width - sourceWidth * scale) / 2, y: (height - sourceHeight * scale) / 2,
    width: sourceWidth * scale, height: sourceHeight * scale};
}

export const downloadableSize = size => Number.isSafeInteger(size) && size > 0 && size < MAX_VIDEO_BYTES;

export function supportedVideoType(Recorder = globalThis.MediaRecorder) {
  if (!Recorder?.isTypeSupported) return null;
  return ['video/webm;codecs=vp9', 'video/webm;codecs=vp8', 'video/webm',
    'video/mp4;codecs=avc1.42E01E', 'video/mp4'].find(type => Recorder.isTypeSupported(type)) ?? null;
}

export class CanvasRecorder {
  constructor(canvas, {Recorder = globalThis.MediaRecorder, now = () => performance.now(),
    onChange = () => {}, onReady = () => {}, onStopping = () => {}} = {}) {
    this.canvas = canvas; this.Recorder = Recorder; this.now = now;
    this.onChange = onChange; this.onReady = onReady; this.onStopping = onStopping;
    this.state = 'idle'; this.bytes = 0; this.reason = ''; this.message = 'Ready to record.';
  }
  get busy() { return this.state === 'recording' || this.state === 'finalizing'; }
  snapshot() {
    return {state: this.state, bytes: this.bytes, message: this.message, reason: this.reason,
      elapsedMs: this.startedAt == null ? 0 : (this.endedAt ?? this.now()) - this.startedAt};
  }
  notify() { this.onChange(this.snapshot()); }
  start(plan) {
    if (this.busy) return false;
    const mimeType = supportedVideoType(this.Recorder);
    if (!mimeType || !this.canvas.captureStream) {
      this.state = 'error'; this.message = 'Video recording is unavailable here. Open this same link in Chrome or Edge.';
      this.notify(); return false;
    }
    this.chunks = []; this.bytes = 0; this.reason = ''; this.failure = null;
    this.startedAt = this.endedAt = null;
    try {
      this.stream = this.canvas.captureStream(plan.fps);
      this.recorder = new this.Recorder(this.stream, {mimeType, videoBitsPerSecond: plan.bitrate});
      this.mimeType = this.recorder.mimeType || mimeType;
      this.recorder.ondataavailable = event => {
        if (event.data.size) { this.chunks.push(event.data); this.bytes += event.data.size; }
        if (this.bytes >= MAX_VIDEO_BYTES) this.failure = 'The browser exceeded 20 MB. No oversized file is offered. Record a shorter clip or use faster playback.';
        if (this.bytes >= STOP_VIDEO_BYTES) this.stop('Size limit reached — partial clip');
        this.notify();
      };
      this.recorder.onerror = event => {
        this.failure = event.error?.message || 'The video encoder failed. Please try again.';
        this.stop('Encoder error');
      };
      this.recorder.onstop = () => this.finish();
      for (const track of this.stream.getTracks()) track.onended = () => this.stop('Capture stream ended — partial clip');
      this.recorder.start(250); // Chunks are NOT guaranteed to arrive exactly every 250 ms.
      this.startedAt = this.now(); this.state = 'recording'; this.message = 'Recording your live camera view…';
      this.notify(); return true;
    } catch (error) {
      this.releaseTracks(); this.state = 'error'; this.message = `Cannot record: ${error.message}`;
      this.notify(); return false;
    }
  }
  stop(reason = 'Stopped by you — clip') {
    if (this.state !== 'recording') return;
    this.reason = reason; this.endedAt = this.now(); this.state = 'finalizing';
    this.message = 'Finalizing video and checking its size…'; this.onStopping(); this.notify();
    if (this.recorder.state !== 'inactive') this.recorder.stop();
    // onstop always finalizes, including the last dataavailable event. Never slice a video blob.
  }
  releaseTracks() {
    for (const track of this.stream?.getTracks() ?? []) { track.onended = null; track.stop(); }
  }
  finish() {
    this.releaseTracks();
    const blob = new Blob(this.chunks, {type: this.mimeType}); this.chunks = [];
    this.bytes = blob.size;
    if (this.failure || !downloadableSize(blob.size)) {
      this.state = 'error'; this.message = this.failure || 'No usable video was captured. Please record again.';
    } else {
      this.state = 'ready'; this.message = `${this.reason}. ${(blob.size / 1e6).toFixed(2)} MB — ready to download.`;
      this.onReady(blob, this.reason);
    }
    this.notify();
  }
}
