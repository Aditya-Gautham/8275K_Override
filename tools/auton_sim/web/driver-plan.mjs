import {drawPlanRobot} from './plan-playback.mjs';

// WebGL-free driver view. The same plan symbol as replay, with live wheel
// tread and a world-fixed floor so forward motion is visible while following.
export function createDriverPlan(container, run = {}) {
  const canvas = document.createElement('canvas');
  const ctx = canvas.getContext('2d');
  if (!ctx) throw new Error('Driver view requires WebGL or Canvas 2D.');
  canvas.setAttribute('aria-label', 'Driver top view: heading, six wheels, lift indicator, claw and toggles');
  canvas.style.cssText = 'display:block;width:100%;height:100%';
  container.appendChild(canvas);
  const bottom = run.config?.bottomHeightIn ?? 6;
  let width, height, ratio, scale, last;

  function resize() {
    width = container.clientWidth;
    height = container.clientHeight;
    ratio = Math.min(window.devicePixelRatio || 1, 2);
    scale = Math.min(width, height) / 34;
    canvas.width = Math.round(width * ratio);
    canvas.height = Math.round(height * ratio);
    if (last) render(last);
  }

  function render(state) {
    last = state;
    if (!width || !height) return;
    const x = width / 2, y = height / 2;
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    ctx.fillStyle = '#111a22';
    ctx.fillRect(0, 0, width, height);
    const pitch = 6 * scale;
    ctx.beginPath();
    for (let i = (x - state.x * scale) % pitch; i < width; i += pitch) {
      ctx.moveTo(i, 0); ctx.lineTo(i, height);
    }
    for (let i = (y + state.y * scale) % pitch; i < height; i += pitch) {
      ctx.moveTo(0, i); ctx.lineTo(width, i);
    }
    ctx.strokeStyle = '#23313c';
    ctx.lineWidth = 1;
    ctx.stroke();
    drawPlanRobot(ctx, {x, y, scale}, state, {
      jawAngle: state.jawAngle, deployed: state.deployed, lift: state.height - bottom,
    }, 39.5 - bottom);

    ctx.save();
    ctx.translate(x, y);
    ctx.rotate(state.heading * Math.PI / 180);
    ctx.scale(scale, -scale);
    for (const side of [-1, 1]) {
      const angle = side < 0 ? state.leftAngle : state.rightAngle;
      const offset = (angle * 1.375 % .55 + .55) % .55;
      for (const axle of [-5.3, .65, 5.1]) {
        const edge = side * 6.32 - .56;
        ctx.fillStyle = '#091117';
        ctx.fillRect(edge, axle - 1.375, 1.12, 2.75);
        ctx.fillStyle = '#a6b7c1';
        for (let i = 0; i < 5; i++) {
          ctx.fillRect(edge + .13, axle - 1.32 + offset + i * .55, .86, .19);
        }
      }
    }
    ctx.restore();
  }

  resize();
  return {render, resize, preset() {}, dispose() { canvas.remove(); }};
}
