// Read-only analysis of the recorded simulation. Never feeds the controllers.
export function deriveMetrics(frames, {windowMs = 100, maxGapMs = 20} = {}) {
  if (!(windowMs > 0 && maxGapMs > 0)) throw new Error('Positive timing limits required');
  const result = frames.map(f => ({t: f.t, vx: null, vy: null, speed: null,
    angular: null, liftSpeed: null, acceleration: null, rawVx: null, rawVy: null}));
  function group(keys, outputs, rawOutputs = []) {
    let start = 0, left = 0;
    for (let i = 0; i < frames.length; i++) {
      const f = frames[i], prev = frames[i - 1];
      const valid = Number.isFinite(f.t) && keys.every(k => Number.isFinite(f[k]));
      if (!valid) { start = left = i + 1; continue; }
      const dt = prev ? f.t - prev.t : 0;
      if (i === 0 || !Number.isFinite(dt) || dt <= 0 || dt > maxGapMs || i === start) {
        start = left = i;
      } else if (rawOutputs.length) {
        keys.forEach((k, n) => result[i][rawOutputs[n]] = (f[k] - prev[k]) * 1000 / dt);
      }
      const boundary = f.t - windowMs;
      if (frames[start].t > boundary) continue;
      while (left + 1 < i && frames[left + 1].t <= boundary) left++;
      const a = frames[left], b = frames[left + 1] ?? a;
      const mix = b.t > a.t ? (boundary - a.t) / (b.t - a.t) : 0;
      keys.forEach((k, n) => {
        const oldValue = a[k] + mix * (b[k] - a[k]);
        result[i][outputs[n]] = (f[k] - oldValue) * 1000 / windowMs;
      });
    }
  }
  group(['x', 'y'], ['vx', 'vy'], ['rawVx', 'rawVy']);
  group(['heading'], ['angular']); // Recorded heading is unwrapped, clockwise-positive.
  group(['height'], ['liftSpeed']);
  result.forEach((r, i) => {
    if (r.vx !== null && r.vy !== null) r.speed = Math.hypot(r.vx, r.vy);
    const p = result[i - 1], dt = p ? (r.t - p.t) / 1000 : 0;
    if (r.speed !== null && p?.speed != null && dt > 0 && dt * 1000 <= maxGapMs) {
      r.acceleration = Math.hypot(r.vx - p.vx, r.vy - p.vy) / dt;
    }
  });
  return result;
}

export function finitePeak(rows, key) {
  let peak = null;
  for (const row of rows) if (Number.isFinite(row[key])) peak = Math.max(peak ?? -Infinity, row[key]);
  return peak;
}
