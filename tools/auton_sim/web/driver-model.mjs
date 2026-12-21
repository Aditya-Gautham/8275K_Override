import {rig} from './mechanism-pose.mjs';

// Keyboard fallback when the team's compiled stick tables aren't available.
function curve(axis) {
  if (!Number.isFinite(axis)) return 0;
  const travel = Math.round(Math.min(1, Math.abs(axis)) * 127) - 10;
  return travel <= 0 ? 0 : Math.sign(axis) * Math.round(10 + travel * 1.019 ** (travel - 117));
}

const rad = Math.PI / 180;
const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));

// Driver practice estimates, not surveyed limits or changes to the robot.
const minRadiusIn = 18, cornerRate = 120 * rad, pivotRate = 180 * rad;
const steerRiseSeconds = .16;

// No field, contacts, control link or playback dependencies. The caller owns
// the clock; the model never advances a route or modifies recorded frames.
export function createDriverModel({config = {}, settings = {}} = {}, profile = null) {
  const radius = (config.wheelDiameterIn ?? 2.75) / 2;
  const track = config.trackWidthIn ?? 10.75;
  const scale = settings.driveScale ?? config.driveSpeedScale ?? 1;
  const fullSpeed = 2 * Math.PI * radius * (config.wheelRpm ?? 450) / 60 * scale;
  const driveTau = (settings.driveResponseMs ?? config.driveResponseMs ?? 80) / 1000;
  const up = settings.liftUpIps ?? config.liftUpIps ?? 47.3;
  const down = settings.liftDownIps ?? config.liftDownIps ?? 75.9;
  const riseTau = (config.liftRiseTauMs ?? 108) / 1000;
  const fallTau = (config.liftFallTauMs ?? 40) / 1000;
  const bottom = config.bottomHeightIn ?? 6;
  const top = Math.max(bottom, 39.5); // Visual travel from ruler footage, not a firmware limit.
  const {downMv=11000, seatMv=8000, manualMv=12000, timeoutMs=5000, seatMs=200, outtakeMs=1000} = profile ?? {};
  const state = {};
  let steering, yawRate, liftSpeed, homeTime, seatTime, toggleTarget, held, buttonState, outtakeSeconds;

  function stop() {
    steering = yawRate = liftSpeed = homeTime = seatTime = 0;
    held = {};
    held.r1 = held.r2 = true; // A held button on entry needs a release.
    buttonState = 0;
    outtakeSeconds = 0;
    toggleTarget = state.deployed;
    Object.assign(state, {speed:0, liftMv:0, halfMv:0, jawTarget:state.jawAngle,
      homing:false, halfOnly:false, clawDrive:0});
    return state;
  }

  function reset() {
    Object.assign(state, {x:0, y:0, heading:0, leftAngle:0, rightAngle:0,
      height:bottom, jawAngle:rig.openAngle, deployed:0});
    return stop();
  }

  function drive(forward, turn, dt) {
    // Ease into keyboard steering. On release the motor response alone
    // provides coast, so a short correction doesn't wind up a long turn.
    const slew = dt / steerRiseSeconds;
    steering = turn ? steering + clamp(turn - steering, -slew, slew) : 0;
    // A/D alone can pivot, but dropping W/S mid-corner must not instantly
    // reverse the inside wheel. Let translation coast down first.
    const pivot = !forward && Math.abs(state.speed) < 1;
    if (pivot && turn) state.speed = 0;
    const halfTrack = track / 2;
    const limit = pivot ? Math.min(pivotRate, fullSpeed / halfTrack)
      : Math.min(cornerRate, Math.abs(forward) / minRadiusIn, fullSpeed / (minRadiusIn + halfTrack));
    const targetYaw = steering * limit;
    const available = fullSpeed - Math.abs(targetYaw) * halfTrack;
    const targetSpeed = clamp(forward, -available, available);
    const blend = driveTau > 0 ? -Math.expm1(-dt / driveTau) : 1;
    const dv = (targetSpeed - state.speed) * blend, dw = (targetYaw - yawRate) * blend;
    state.speed += dv;
    yawRate += dw;
    const travel = targetSpeed * dt - dv * driveTau;
    let yaw = targetYaw * dt - dw * driveTau;
    if (!pivot) {
      // Bound actual curvature even while leaving a pivot or changing direction.
      const maxYaw = Math.min(cornerRate * dt, Math.abs(travel) / minRadiusIn);
      yaw = clamp(yaw, -maxYaw, maxYaw);
      const maxRate = Math.min(cornerRate, Math.abs(state.speed) / minRadiusIn);
      yawRate = clamp(yawRate, -maxRate, maxRate);
    }
    state.leftAngle -= (travel + yaw * halfTrack) / radius;
    state.rightAngle -= (travel - yaw * halfTrack) / radius;
    const mid = state.heading * rad + yaw / 2;
    const chord = travel * (Math.abs(yaw) < 1e-8 ? 1 : 2 * Math.sin(yaw / 2) / yaw);
    state.x += chord * Math.sin(mid);
    state.y += chord * Math.cos(mid);
    state.heading += yaw / rad;
  }

  function liftCommand(raise, lower) {
    state.halfOnly = !!lower && !raise && state.height <= bottom;
    state.liftMv = state.homing ? (state.height <= bottom ? -seatMv : -downMv)
      : raise === lower || state.halfOnly ? 0 : raise ? manualMv : -manualMv;
    state.halfMv = state.halfOnly ? -manualMv : state.liftMv;
  }

  function lift(dt) {
    const mv = state.liftMv;
    if (state.homing) {
      homeTime += dt;
      if (state.height <= bottom) seatTime += dt;
      if (homeTime >= timeoutMs/1000 - 1e-9 ||
          (state.height <= bottom && seatTime >= seatMs/1000 - 1e-9)) state.homing = false;
    }
    if (!mv) { liftSpeed = 0; return; }
    // Same fitted 8–12 V interval and powered response as host/runtime.cpp.
    const tau = mv > 0 ? riseTau : fallTau;
    const target = mv > 0 ? up : -down * (60.1 + (Math.abs(mv) - 8000) / 4000 * (75.9 - 60.1)) / 75.9;
    const dv = (target - liftSpeed) * (tau > 0 ? -Math.expm1(-dt / tau) : 1);
    state.height = clamp(state.height + target * dt - dv * tau, bottom, top);
    liftSpeed = state.height === bottom || state.height === top ? 0 : liftSpeed + dv;
  }

  function step(input = {}, dtSeconds = 0) {
    let raise = !!input.raise, lower = !!input.lower, home = input.home && !held.home;
    const seconds = Number.isFinite(dtSeconds) ? Math.max(0, dtSeconds) : 0;
    if (input.pad) {
      // The C++ profile supplies lift and B decisions. R1/R2 use elapsed time
      // here because a button transition table has no clock.
      if (!profile) return stop();
      const mask = +raise | (+lower<<1) | (+input.home<<2) | (+input.r1<<3) | (+input.r2<<4);
      [buttonState,raise,lower,home] = profile.transitions[buttonState][mask];
      if (!outtakeSeconds && input.r2 && !held.r2) {
        outtakeSeconds = outtakeMs / 1000;
        state.jawTarget = rig.openAngle;
      } else if (!outtakeSeconds && input.r1 && !held.r1) {
        state.clawDrive = state.clawDrive === 1 ? 0 : 1;
        if (state.clawDrive) state.jawTarget = 0;
      }
      if (outtakeSeconds) {
        outtakeSeconds = Math.max(0, outtakeSeconds - seconds);
        state.clawDrive = outtakeSeconds ? -1 : 0;
      }
    } else {
      // Keyboard practice keeps single-tap close/open with no spinning intake.
      if (input.open && !held.open) state.jawTarget = rig.openAngle;
      else if (input.close && !held.close) state.jawTarget = 0;
    }
    if (raise || lower) state.homing = false;
    else if (home && !state.homing && state.height > bottom) {
      state.homing = true;
      homeTime = seatTime = 0;
    }
    if (input.toggle && !held.toggle) toggleTarget = toggleTarget >= .5 ? 0 : 1;
    held = {home:input.home, close:input.close, open:input.open, toggle:input.toggle,
      r1:input.r1, r2:input.r2};

    const forward = fullSpeed * axisOutput(input.throttle, profile?.throttle);
    const turn = axisOutput(input.turn, profile?.turn);
    const steps = Math.ceil(seconds / .005);
    liftCommand(raise, lower);
    for (let i = 0; i < steps; ++i) {
      const dt = seconds / steps;
      drive(forward, turn, dt);
      lift(dt);
      liftCommand(raise, lower);
      const jawStep = rig.openAngle * dt * 1000 / rig.jawMs;
      state.jawAngle += clamp(state.jawTarget - state.jawAngle, -jawStep, jawStep);
      const flapStep = dt * 1000 / rig.toggleMs;
      state.deployed += clamp(toggleTarget - state.deployed, -flapStep, flapStep);
    }
    return state;
  }
  reset();
  return {state, step, stop, reset};
}

function axisOutput(axis, table) {
  if (!Number.isFinite(axis)) return 0;
  return (table ? table[127 + Math.round(clamp(axis,-1,1)*127)] : curve(axis)) / 127;
}
