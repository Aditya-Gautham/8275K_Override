# Elims opener — reverse rear-claw approach

## Current driver method: R1 cascade return

This driver-only method is separate from the historical autonomous route below.
A fresh R1 press replaces the former Y return binding and uses
`cascade_home::PidController` from `include/cascade/home_pid.hpp` to approach the
estimated floor height of 3.8 in. If there is no simultaneous fresh B press, R1
may open the claw once when the request starts. It does not force the claw open
again while the return is active. B remains live and can open or close H during
either return stage; on a simultaneous fresh B/R1 tick, B has priority. Holding
R1 does not restart the request, and a button held on driver entry is consumed.
Disabled or autonomous B/R1 presses do not queue driver actions. L1/L2 manual
input retains priority and cancels the return. The existing persistent 10-ms
sampler remains the sole lift-output writer; disable, cancellation, stale inputs
or invalid height feedback stop the request. Autonomous height requests retain
the separate existing `cascade_home::Controller` and their voltage settings;
this change does not tune them.

The method uses constant voltage followed by QUICK PID within one continuous
return request. Above 5 in of remaining estimated distance, FULL commands 12000 mV
toward the same final 3.8-in target: normally downward from a raised lift. It does
not run the far PID or derivative braking. FULL means powered movement, not a
stationary brake HOLD or a measured physical speed. When `abs(target - height)`
is at most 5 in it switches once to QUICK, unless a stop condition already applies. On a
descent this threshold is an estimated height of 8.8 in, not 5 in above the floor.
Starting within 5 in selects QUICK immediately, skipping FULL.
The stage stays QUICK even if the remaining distance subsequently grows; a fresh
request selects its starting stage again. `quickDistanceIn=0` disables the handoff
in the generic configuration; the active driver configuration sets it to 5.
Both stages always calculate error to the same final 3.8-in target; the handoff
height is not a separate target, and stopping tolerance remains +/-0.5 in, not 5 in.

Handoff clears the integral but preserves filtered measured velocity, previous
height/sample time, direction and the original timeout. It adds no intermediate
target, stop, brake-mode transition or second request. This is continuous control,
not guaranteed perfectly continuous voltage: switching from fixed drive to PID can
step or reverse the command, and QUICK zero/opposing outputs remain possible.
QUICK names a gain set, not a verified faster or non-oscillating physical response.
The tunables are in `returnHomeConfig` in `include/subsystems/cascade_config.hpp`:

- FULL uses `coarseVoltageMv=12000`, not the retained coarse P/I/D fields
  (700/0/200). Setting this field to zero selects generic coarse PID; it does not
  mean a zero-voltage stop. The current FULL stage applies no PID slowdown.
- QUICK P/I/D = 800/0/240, using `e = target - estimated height` and
  `P*e + I*integral(e dt) - D*velocity`. Units are mV/in for P, mV/(in·s) for I
  and mV/(in/s) for D. I is disabled. These gains are provisional and physically
  unvalidated, not evidence that rapid direction changes or oscillation are fixed.
  Filtered velocity continues updating during FULL and across the switch, with
  a 50-ms filter and elapsed time in seconds. The 800-mV integral-contribution
  limit matters only if I is later enabled.
- Both stages have a 12000-mV cap. QUICK's nonzero target-directed drive has a
  2000-mV minimum; opposing damping and exact zero are not boosted. FULL uses its
  fixed command instead of a PID floor. Every exit still commands zero. These
  are voltage commands, not physical-speed or stopping-distance guarantees.
- Both stages retain target 3.8 in, tolerance ±0.5 in, one original 10-s timeout,
  and maximum feedback age 100 ms. The handoff does not restart the deadline.
  The first tolerance entry completes the request; crossing beyond the
  target outside tolerance stops it as OVERSHOT. An exited request does not
  automatically restart or hunt back to target. An estimate below target can
  command raising, and QUICK's D can command upward braking during descent.

While the R1 return is active, the sampler snapshots each motor's previous brake
mode once and selects COAST. Releasing R1 does not change this: the return is a
one-press action. On completion, crossing, cancellation, timeout, feedback fault
or mode change, the previous modes are restored before the next motor output
(normally all HOLD). Manual takeover and autonomous requests also restore them.
A failed brake-mode read uses the last known snapshot, initially HOLD.
COAST affects zero-output behavior only; PID damping can still command opposing
voltage. COAST selection itself does not change PID gains, targets, voltage limits
or manual/autonomous speeds. The Brain R1 line shows FULL/QUICK alongside the
request status; this is the current/last gain stage, not a second motion request.

Completion/fault/cancellation requests zero motion output and the restored
brake behavior, not continued height-PID regulation. Neither HOLD nor the estimated
tolerance proves physical clearance or guarantees no bottom impact. With I disabled,
friction can also leave the lift short of tolerance until timeout. No bottom-limit
switch or new physical endpoint measurement is added.

Before accepting the method, test from several measured heights and loads with a
clear mechanism and a reliable stop available. Measure bottom impact, overshoot,
settled physical height, direction changes and holding behavior. Check both a
FULL-to-QUICK descent and a direct QUICK start, the threshold transition and
original deadline. In particular, verify that the remaining 5 in is sufficient
to arrest the loaded descent without bottom impact; no such stopping-distance
or no-oscillation result is established. Do not infer a smooth handoff from host
tests. Verify R1 held/re-press behavior, B during both FULL and QUICK, simultaneous
B/R1 priority, the one-time start-open action, L1/L2 takeover, disable/re-enable,
sensor loss and timeout. B can now close the claw while the cascade is descending;
there is no jaw-arrival, clearance or pressure feedback. Host tests cannot
establish these physical outcomes. Tune only from recorded measurements.

## Historical autonomous implementation

> Historical Jerry (72) implementation record. Superseded by
> [Jerry (73): direct point moves and turns](elims-path73.md).
> The current Elims routine no longer uses moveToPose or the curve-speed setting below.

## Target and intent

The operator supplied Jerry path (72) as an approach reference, confirmed that
the start is the odometry center, the endpoint is the claw target, and the nose
starts at 180 degrees. They selected one continuous reverse-oriented approach
with maximum output 127 rather than a separate staging stop or final speed cap.
The claw defaults closed from construction/startup. The opener reverses toward
the goal while raising/positioning the cascade to 10 inches, then opens after
the drive attempt has stopped. Lift outcomes are report-only, not drive/release gates.
This is an implementation record, not a record
of a completed physical trial or student-authored notebook reflection.

Frame: field-center origin, +X right/east, +Y forward/north, zero heading north,
clockwise positive. Odometry remains centered on the robot. Rear-claw offset is
forward -9 inches and sideways 0 inches. For forward offset f, right offset r,
and nose heading h:

```
claw_x = center_x + f*sin(h) + r*cos(h)
claw_y = center_y + f*cos(h) - r*sin(h)
```

The inverse helper subtracts that offset. Start center is
`(-6.75,-63.75,180°)`; desired claw is `(-24,-48,90°)`; required center target is
`(-15,-48,90°)`. Initial claw position is `(-6.75,-54.75)`.
Pass nose 90 degrees and `forwards=false`; do not flip the requested heading to
270 degrees. LemLib already changes the movement frame internally for reverse.

The exported third column is speed, not heading. The appended zero-speed ghost
point `(-44,-47.986)` is not a second destination. Only the intended endpoint is
used. This command approximates the approach, not the exact Bézier curve. The
nose changes through the curve and is constrained to 90 degrees near arrival;
the tank drive cannot hold a constant heading while tracing a lateral curve.
One continuous command does not guarantee uninterrupted backward motion:
settling may include rotation or a short forward correction.

## Controller and results

`elims()` declares the seed and claw target, converts to the center goal,
starts the cascade without waiting, then immediately submits one owned Pose request.
The lift and drive run concurrently on their existing persistent owners; their
individual loop timing is not a promise of physically synchronized acceleration.
Maximum 127 is an output ceiling, not a
constant voltage demand. Minimum output and early-exit range are zero, lead is
0.6, horizontal drift is 8, timeout is 5000 ms, and timeout policy is Continue.
The curve-speed value was increased from 2 to 8 to raise the controller's
curvature-based output ceiling by sqrt(8/2)=2. Maximum stays 127; PID gains,
slew, geometry and final heading remain unchanged. This is not measured 2x
physical speed. Higher cornering output needs clearance and slip testing.
Seed/reset happens once. No distance-wall reset, EKF, simulation or gain changes
are part of this routine.

The existing Elims selector slot (index 5) is reused; no new case is added. No
`reverseToClawPose` helper was introduced. In the routine the lift step is explicit:

```cpp
cascade_bringup::startMoveToHeight(10.0); // nonblocking; failure is reported, not a drive gate
// Run reverse approach with TimeoutPolicy::Continue, then open while still
// enabled-autonomous. No lift-success wait or cross-subsystem health dependency.
```

This uses the same calibrated P10 scale, 6-inch startup height, zero reversal
slack model, and 2-inch extension compensation. No reset or recalibration occurs
when the request starts. The existing return-home controller is reused with a
10-inch target: 12V travel, 3V within 3 inches of target, first entry into the
0.5-inch tolerance, and a 10-second timeout. Starting above target lowers toward
it; starting in tolerance issues zero. Overshooting outside tolerance, invalid
feedback, cancellation, or timeout stops only the lift, with its status displayed.
A start rejection or failed lift target never inhibits the drivetrain. Normal
end-of-routine cleanup cancels the lift if still moving when the drive ends.
The motion runner opens RESULTS; CASCADE retains the lift diagnostics.
The callback publishes the lift request without owning the
cascade mutex; its existing persistent 10ms sampler owns lift updates and removes
voltage on completion, faults or leaving enabled autonomous. Mode changes
invalidate old requests; they cannot resume in driver control.
Manual/Y inputs and stop requests now also publish atomically; the sampler is
the sole lift-output owner. On any new mode/stop generation it cancels both old
controllers before consuming fresh requests, so fresh driver input cannot resume
an old Y return. The driver's home-active query is an atomic snapshot, not a
callback-held mutex. Manual input older than 50ms is stopped. The intended stop
response is the next scheduled sampler tick; actual RTOS/device stop timing must
still be measured physically.

All three lift motors retain coast. Reaching estimated 9.5–10.5 inches does not
establish stationary/held physical clearance: no powered height hold is added
during the approach. Test coast-down/droop and physical clearance before accepting
this sequence. B/Y/L1/L2 bindings are unchanged. General program startup now
commands H closed (false), including its constructor value, with no initial
open pulse. First B opens it. Elims does not issue another close command.
Valve polarity was corrected after the operator observed opening on program
start and closing with the program off: H=false now means closed and H=true
means open. Only valve mapping changes; the parallel lift/drive sequence is
unchanged. Verify the corrected physical action after downloading the rebuild.
This is a program-start default, not an autonomous-entry reset: a claw left open
by B, Y or a previous completed route stays open until explicitly closed or the
program restarts. Set up the preload accordingly before enabling autonomous.
No added pneumatic settling delay or jaw-position feedback is assumed.
Place and secure the preload during setup and physically verify capture timing.

The final `manualClaw.open()` runs after an accepted drive attempt has stopped
and its zero-output/idle acknowledgement has arrived, even if it timed out or
faulted, provided autonomous is still enabled and the routine was not cancelled.
There is no lift completion wait or optional lift-health callback in the drive
runner. Timeout rows remain yellow; motion faults remain red. RESULTS also shows
the independent lift state: START REJECTED, TIMEOUT, OVERSHOT or SENSOR FAULT.
Tolerance/lift failures no longer abort Elims or prevent its release action.
Release on failure may occur away from the intended goal: a completed attempt
is not proof of arrival. Rejected drive requests or missing zero-output
acknowledgement are not treated as completed attempts. Disable/cancellation still
prevents further actuation and retains the claw's last command.

The runner's boolean now means accepted and acknowledged-stopped, not accuracy
success. Actual exit reasons remain in RESULTS/telemetry; future sequences default
to Continue-on-timeout/fault while safe motion remains possible, with Abort
available explicitly. Invalid drivetrain
feedback, nonfinite outputs, disable, cancellation and unsafe ownership still
stop affected motion; no blind runaway command is added. Benchmarks retain their
explicit timeout policies and unchanged gains.

Pose uses the unchanged normal translation P=4.1/I=0/D=4 and moving-heading
P=1/I=0/D=30 settings. Translation bands are 0.5 in/100 ms and 0.75 in/300 ms;
heading bands are 1 degree/100 ms and 2 degrees/500 ms. Both center-distance and
final-heading windows must currently be satisfied: both small yields
SMALL_SETTLE; otherwise a valid small/large combination yields LARGE_SETTLE.
Each local window resets after leaving its own band, including after previously
settling. Point/Turn and common ExitCondition behavior are not changed.

Near the goal, the retained controller drives using the position error projected
onto its heading. A remaining sideways error with the nose already aligned can
therefore stall and time out. The Euclidean success check deliberately refuses
to label that case successful. Physical trials must establish whether this
approach is sufficient; do not bypass the error check to make a trial green.

The adapted LemLib boomerang controller uses the persistent worker, bounded
250-ms acquisition, scope cleanup, generation cancellation and existing sole
drivetrain-output owner. No asynchronous borrowed-reference task, direct motor
commands or per-loop serial debugging remain in this pose path. Zero-distance
and cardinal-heading curvature calculations are finite, including heading-only
settling. Invalid computations fault and stop. Motion remains autonomous-only;
startup, driver input, Brain selection and USB cannot launch it.

Elims Opener replaces the deferred 45-degree test at default selector index 5.
Forward 48 and the 90/135/180 benchmarks remain registered and unchanged. Manual
driver/claw/cascade controls and controller LCD behavior remain unchanged. CSV capture is still
disabled; retained schema/parser support recognizes POSE for future use.

Brain RESULTS automatically opens and shows the usual center/heading result,
plus the odometry-derived claw goal, current/final estimate and error for this
single-step route. Green means configured controller exit, not measured physical
accuracy. A center error of 0.75 inch combined with 2-degree heading error can
produce about 1.06 inches of claw error: report these separately.

## Validation evidence and remaining physical work

Host tests execute the actual Point/Turn/Pose controller, PID, timer and exit
sources against a controlled fake clock/pose/output adapter. They are not a
physical dynamics simulation. Coverage includes offset round trips and cardinal
headings/wraparound, reverse nose conventions, heading-only motion, current
settling windows, cross-track false-success prevention, output ceiling, timeout,
cancellation/reuse, invalid sensors/numbers and bounded acquisition failures.
Additional source contracts check autonomous-only dispatch and preserved gains.
Build/test outcomes are reported in the handoff, not substituted for robot trials.

The preceding drive-only implementation verification completed: normal `make -j4` succeeded and
`python3 -m unittest discover -s tests -p 'test_*.py'` passed all 35 tests,
including the retained collector's POSE parser/export fixture. The documentation
agent reviewed the implementation and explanations; no blocking defect was
identified. Physical acceptance below remains pending.
The earlier lift-first change additionally exercised target-10 control from below/above,
tolerance, crossing, cancellation, timeout and feedback faults using the reused
pure controller, with source contracts for request publication and mode guarding.
Normal PROS build and all 36 tests passed for the lift-first integration; the
documentation review additionally checked callback ownership and cancellation.
The preload/release follow-up builds successfully and passes all 37 tests,
including release ordering and successful-outcome gating. Documentation review
found no blocking outcome-gating issue. Pneumatic timing/retention must still be
checked on the robot; no physical trial is claimed here.
The subsequent startup-closed/parallel-motion clarification builds successfully
and passes all 37 tests. Tests cover constructor/initialize polarity and first-B
behavior, nonblocking lift publication, guarded drive dispatch and release after
both completions. Documentation-agent review found no blocking concurrency or
release-gating defect. Simultaneous physical clearance remains unvalidated.
The latest report-only/faster-curve revision also builds and passes all 37 tests.
Its actual-controller fixture confirms the curvature-derived lateral ceiling
doubles at drift 8 versus 2; this is a command calculation, not measured robot
speed. Exit-policy tests cover continuation after timeout/fault and cancellation
remaining terminal. Source checks preserve acceptance/stop acknowledgement and
the lift's diagnostic-only role. Documentation review found no blocking issue.

Before the first physical run:

- Verify the full swept robot footprint clears the field and goal, not just the
  endpoint. Start at the declared center/heading with the area clear.
- Check the existing 6-inch bottom reference and compensation, measure the
  physical claw height after the lift stops, and verify it does not drop into the
  approach path under coast. Validate clearance during simultaneous lifting and
  reversing, not only at the final position. A lift fault must be visible without
  stopping a healthy drive. Verify release behavior on failed drive outcomes.
- Confirm autonomous enable/disable stops outputs and driver entry cannot
  retain an autonomous command. Keep a reliable disable method available.
- Check the reverse curve and final nose direction. Measure final claw contact
  location independently of the odometry estimate.
- Initial acceptance targets: physical claw error at most 0.75 inch and nose
  error at most 2 degrees. Record measured results before accepting or tuning.
- Record timeout/faults as such; do not restage silently or claim heading lock,
  exact trajectory, clearance or endpoint accuracy from compilation alone.

No program download, commit or push is part of this implementation.

## Credits

The boomerang/carrot and speed-restriction approach is adapted from the existing
local LemLib `moveToPose` implementation; its MIT license remains at
`include/lemlib/LICENSE`. No Jerry exporter code was imported. Format references:
[Jerry LemLib v0.5 documentation](https://docs.path.jerryio.com/docs/formats/LemLibFormatV0_5)
and [Jerry exporter source](https://github.com/Jerrylum/path.jerryio/blob/main/src/format/LemLibFormatV0_4/index.tsx).
Students should review the helper, ownership changes, tests and physical results
and author their own notebook decisions/reflections with appropriate credits.
