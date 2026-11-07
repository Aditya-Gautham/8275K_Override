// Cached plot backgrounds: playback redraws the cursor, not thousands of points.
export function createCharts(frames, metrics, seek) {
  const specs = [
    ['speedChart', metrics, [['speed', '#68d4e7']]],
    ['angularChart', metrics, [['angular', '#68d4e7']]],
    ['accelerationChart', metrics, [['acceleration', '#68d4e7']]],
    ['heightChart', frames, [['targetHeight', '#9babbc'], ['height', '#68d4e7']]],
    ['commandChart', frames, [['left', '#68d4e7'], ['right', '#cfabfa']], [-127, 127]],
    ['liftSpeedChart', metrics, [['liftSpeed', '#68d4e7']]],
  ];
  const start = frames[0]?.t ?? 0, end = frames.at(-1)?.t ?? 1, span = Math.max(1, end - start);
  const plots = specs.map(([id, rows, series, range]) => {
    const canvas = document.getElementById(id), cache = document.createElement('canvas');
    let low = 0, high = 0;
    if (range) [low, high] = range;
    else {
      for (const row of rows) for (const [key] of series) if (Number.isFinite(row[key])) {
        low = Math.min(low, row[key]); high = Math.max(high, row[key]);
      }
      const pad = Math.max(1, high - low) * .08;
      low = low < 0 ? low - pad : 0; high = high > 0 ? high + pad : 1;
    }
    let cachedSize = '';
    const x = (t, w) => 50 + (w - 64) * (t - start) / span;
    canvas.onclick = e => {
      const r = canvas.getBoundingClientRect();
      const fraction = Math.max(0, Math.min(1, (e.clientX - r.left - 50) / Math.max(1, r.width - 64)));
      seek(start + fraction * span);
    };
    return {draw(time) {
      const w = canvas.clientWidth, h = canvas.clientHeight, ratio = Math.min(devicePixelRatio, 2);
      if (w < 70 || !h) return;
      const size = `${w}/${h}/${ratio}`;
      const y = value => h - 29 - (h - 47) * (value - low) / (high - low);
      if (cachedSize !== size) {
        cachedSize = size;
        cache.width = canvas.width = Math.round(w * ratio); cache.height = canvas.height = Math.round(h * ratio);
        const ctx = cache.getContext('2d'); ctx.scale(ratio, ratio); ctx.font = '10px system-ui';
        ctx.textAlign = 'right'; ctx.fillStyle = '#a2b5c3'; ctx.lineWidth = 1;
        for (let tick = 0; tick <= 4; tick++) {
          const value = low + (high - low) * tick / 4, py = y(value);
          ctx.strokeStyle = '#304451'; ctx.beginPath(); ctx.moveTo(50, py); ctx.lineTo(w - 14, py); ctx.stroke();
          ctx.fillText(value.toFixed(high - low > 20 ? 0 : 1), 43, py + 3);
        }
        ctx.textAlign = 'center';
        for (let tick = 0; tick <= 4; tick++) {
          const t = start + span * tick / 4;
          ctx.fillText(`${(t / 1000).toFixed(1)}s`, x(t, w), h - 9);
        }
        for (const [key, color] of series) {
          ctx.strokeStyle = color; ctx.lineWidth = 1.6; ctx.beginPath();
          let connected = false, previousTime;
          for (const row of rows) {
            if (!Number.isFinite(row.t) || !Number.isFinite(row[key])) {connected = false; continue;}
            if (previousTime != null && (row.t - previousTime > 20 || row.t <= previousTime)) connected = false;
            connected ? ctx.lineTo(x(row.t, w), y(row[key])) : ctx.moveTo(x(row.t, w), y(row[key]));
            connected = true; previousTime = row.t;
          }
          ctx.stroke();
        }
      }
      const ctx = canvas.getContext('2d');ctx.setTransform(1,0,0,1,0,0);ctx.clearRect(0,0,canvas.width,canvas.height);ctx.drawImage(cache,0,0);ctx.scale(ratio,ratio);
      const cursor = x(time, w); ctx.strokeStyle = '#ffc885';ctx.lineWidth = 1;ctx.setLineDash([4,3]);ctx.beginPath();ctx.moveTo(cursor,12);ctx.lineTo(cursor,h-29);ctx.stroke();ctx.setLineDash([]);
    }};
  });
  return {draw(time) {plots.forEach(p => p.draw(time));}};
}
