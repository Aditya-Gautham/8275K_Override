# Elims — Jerry (73), direct point moves and turns

## Current hand-tuned route and forward retreat

Controller endpoint report: at the end of `elims()`, capture odometry once and
show `End H` (degrees), `End X` and `End Y` (inches) on the three controller
rows. The existing UI task is the only LCD writer. Retain this snapshot through
disable; restore normal lift diagnostics on enabled driver entry, and clear it
at the next Elims start. This is an odometry estimate, not measured ground truth.
The report change preserves subsequent user-edited route values in source;
the route listing below records an earlier iteration. Build and the targeted
controller-report regression pass; no physical LCD validation is claimed.

The user hand-edited the opener after the initial implementation. Preserve
these settings rather than restoring the original geometric proposal:

1. Start at (-6.75,-63.75,180); request lift to 12 inches concurrently.
2. Reverse to (-6.75,-60), 1000 ms, minimum output 30.
3. Turn to 145 degrees, 1000 ms, minimum output 60, normal selector 0.
4. Reverse to (-24,-48), 1000 ms, minimum output 45. This is now the actual
   robot-center command as hand-tuned; no final 90-degree turn is present.
5. After acknowledged drive stop and enabled-autonomous checks, open the claw.
6. Replace any remaining lift raise request with a nonblocking return to
   6 inches, while driving forwards to (-10,-52), 1000 ms, minimum output 45.

The lift return uses the same shared controller/configuration as driver Y:
0.5-inch tolerance, 3-inch slow approach zone, 12V travel/3V approach,
10-second timeout and coast release. It is not a synthetic controller-button
press. Lift faults remain report-only for driving. The open claw stays open.
The forward retreat may finish before the lift; the routine then waits for the
bounded lift request to finish or fail before autonomous cleanup cancels it.
Its result is report-only, not a drive gate. Disable cancels powered movement.
All drive calls retain default maximum output 127. Minimum outputs enable
target-crossing exits; they do not guarantee physical endpoint accuracy.

The sections below record the original proposal, not the current hand-tuned
waypoints or a claim of their physical accuracy.

## Original proposal (historical)

This supersedes the earlier Jerry (72) boomerang opener. No physical results
are claimed for this route. The user requested direct Claude-branch-style
`chassis.moveToPoint(...)` / `chassis.turnToHeading(...)` calls, no `moveToPose`,
and maximum output available before reducing it based on testing.

## Route and coordinate interpretation

Frame remains +X right, +Y forward, heading zero +Y and clockwise positive.
The user confirmed the final point is still the rear claw's contact target,
not the odometry center. Odometry is not moved to the claw.

| Stage | Robot-center target | Nose heading / action |
| --- | --- | --- |
| Start | (-6.75, -63.75) | Set 180 degrees once |
| First endpoint | (-6.75, -60) | Reverse 3.75 inches, starting at 180 |
| Aim second leg | Same location | Turn to 145.4915 degrees |
| Final center | (-15, -48) | Reverse toward point |
| Goal orientation | Same location | Turn to 90 degrees, then open claw |

The reverse leg bearing is `180 + atan2(-15+6.75, -48+60)` in degrees, or
145.4915 degrees. Both turns use existing normal selector 0, not the undershooting
short-turn preset. Final 90-degree nose heading and a 9-inch rear offset put the
claw at (-24,-48). Intermediate (-6.75,-60) is a robot-center waypoint. The
exported third CSV column is speed, not heading; headings come from endpoint
metadata. The appended ghost point (-40.418,-36.579) is not a destination.

Both moves and both turns use maxSpeed 127 (the first move uses that default).
The first short reverse leg also has minSpeed 40: this enables target-crossing
early exit; settling, timeout and fault exits remain possible. The worker still stops
the drivetrain before the next turn. The final reverse leg retains minSpeed zero.
Timeouts are 1500, 1500, 2500,
and 1500 ms respectively. There is no new 300/500ms observation pause between
direct calls. Each controller still stops/acknowledges zero before the next call;
these are staged movements, not a continuous Bézier follower or motion chain.
Maximum 127 is a ceiling, not constant 12V: existing PID, slew and final-distance
braking still determine output and stop accuracy. The old Point close-mode
maximum rewrite (often 60) is removed. PID gains and exit bands are unchanged,
but Forward 48 shares that controller, so its earlier physical acceptance does
not validate this changed output profile. Retest rather than claiming identical
benchmark dynamics.

## Mechanisms and fault policy

Claw H defaults closed from construction/startup: false=closed, true=open.
First B opens it; disable/mode changes retain its last command. Elims does not
re-close it if a previous release or B/Y left it open; set up preload accordingly.
Lift-to-10 starts with the reverse leg, using the existing 6-inch bottom,
measured P10 scale, 2-inch compensation, motor directions and coast behavior.
Lift faults/status are independent of driving and remain visible on RESULTS.

Timeout/tolerance failures are recorded, not whole-route aborts. The script
continues to later calls when safe feedback permits. Unusable drivetrain feedback
prevents affected movement; subsequent entered calls are recorded as SKIPPED.
Disable/cancellation, nonfinite outputs, overflowing 64 motion rows or failed
stop acknowledgement still inhibit unsafe outputs. Release needs an enabled,
uncancelled worker and acknowledged-zero outputs, not tolerance/lift success.
Therefore release after a failed attempt may be off-goal. No guarantee of physical
arrival or clearance is implied by a green row or an issued valve command.

## Integration and evidence

Only the existing Elims selector slot is used. Autonomous dispatch publishes a
static function pointer to `runAuton`; startup, driver and screen cannot launch
the script. The persistent worker executes `elims()`. Point/Turn hooks recognize
only direct calls in that worker, copy their parameters into owned requests, and
use the existing instrumented synchronous controllers. An execution guard avoids
recursive interception. No callback-owned motor lock, temporary captured task or
new drivetrain writer is introduced. Default `async` calls are synchronous in
this registered-script context; other unmanaged async calls remain rejected.

Students can add another direct call in `elims()` without defining request arrays
or updating a step count. RESULTS appends each entered command in order, with
the actual exit reason, errors, gains and timings. It retains lift status in the
footer and paginates longer runs. A script cancelled before entering any motion
can have zero rows; it must not be described as successful travel.

CSV remains disabled. If enabled later, dynamic scripts buffer telemetry until
the script ends, then backfill with stable record IDs after the final step count
is known. The retained parser accepts explicitly dynamic zero-step archives.
No serial I/O occurs inside motion control.

Host validation covers the real Point/Turn controller interception, parameter
copying, no unmanaged output, existing exits/cancellation, endpoint/offset and
reverse-heading regression, row limits/skips and dynamic archive parsing.
Host checks do not prove RTOS latency, physical speed, stopping or clearance.

Before accepting the route physically, verify disable stopping, first reverse
direction, simultaneous lift clearance, both stationary turn claw sweeps, actual
claw contact point and final heading. The final turn swings the rear claw into
position; check the entire swept footprint, not just the center point. Measure
and record errors before adjusting parameters. No download/commit/push is automatic.

Existing LemLib MIT credits/license are retained. The calling-style reference
was the locally available Claude branch commit 268f52c; no fetch, merge or pull
was performed and no teammate hardware configuration was copied.

Host validation: the normal PROS build and all 39 host regressions passed.
These checks do not establish physical clearance, speed, or endpoint accuracy.
