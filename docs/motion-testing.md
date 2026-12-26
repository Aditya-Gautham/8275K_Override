# Autonomous motion tests and evidence capture

## What changed, and what did not

PID values now live in `include/robot/motion_config.hpp`. All eight PID gain sets,
settle times and slew values match the team baseline numerically. After the
operator reported the first Forward 24 run stopped a little under one inch short
(logged exit: LARGE_SETTLE; odometry error: 0.903 inches), the default translation
bands alone were changed to 0.5 inches/100 ms and 0.75 inches/300 ms. Alternate
translation and turn configurations are unchanged. This is a test refinement,
not evidence that the new endpoint accuracy has passed physical validation. There is
no automatic distance/angle-based selection. Point selector 0/1 chooses both
translation and steering gains; turn selector 0/1/2/3 explicitly chooses default,
short, 135 and 180 configurations. Labels do not establish physical tuning.

The installed PID algorithm, odometry equations, pod offsets/reversal, driver
input curves and mechanism logic are unchanged. Three LemLib paths are adapted:
`moveToPoint`, `turnToHeading` and `moveToPose`. Their supported active entry is the test
runner, not unmanaged asynchronous calls. Other legacy routes remain blocked;
do not enable them without migrating their motion ownership and testing them.
Point no longer rewrites its requested maximum near the target. All current
Elims calls request 127, but PID/slew/distance braking still apply. This output
profile change also affects the retained Forward 48 controller; its older
physical benchmark does not validate the new speed profile.

The earlier driver-start spin is still absent. Initialization starts passive
tasks only. Selection, display and USB cannot launch autonomous movement. Only
enabled autonomous dispatch accepts a code-defined sequence.

## Authoring a sequence

The current default is Elims Opener in `elims()`: the claw starts closed and the
cascade moves toward 10 inches concurrently with two point moves and two turns using normal
translation and moving-heading settings. Forward 48, Turn 90 CW, Turn 135 CW and
Turn 180 CW remain selectable benchmarks. The 45-degree short test is deferred
and no longer registered. See [Jerry (73) Elims](elims-path73.md) for target geometry.
Each has its pose and steps declared in `src/autons.cpp`. The direct-call route
is published to the persistent worker by `runAuton` in autonomous dispatch.
Its body is ordinary calls; timeout/fault reports do not abort the script:

```cpp
chassis.setPose(-6.75, -63.75, 180);
cascade_bringup::moveToHeight(10.0); // Report-only; don't wait.
chassis.moveToPoint(-6.75, -60, 1500, {.forwards = false, .minSpeed = 40});
chassis.turnToHeading(145.4915, 1500, {.maxSpeed = 127, .pidSelector = 0});
chassis.moveToPoint(-15, -48, 2500, {.forwards = false, .maxSpeed = 127});
chassis.turnToHeading(90, 1500, {.maxSpeed = 127, .pidSelector = 0});
if (!pros::competition::is_autonomous() || pros::competition::is_disabled() || routeFault.load()) return;
if (!motiontest::stopped()) return;
manualClaw.open();
```

For turns use `Kind::Turn`, target.heading in degrees, and an explicitly chosen
selector/direction if required. X/Y are ignored by the turn controller. Point
target.heading is not a heading constraint: its controller steers dynamically
toward the point. Never reinterpret Point target.heading as a commanded turn.
Request IDs are assigned 1..N by the runner. Up to 64 steps and 120 seconds per
run are supported. Oversized, invalid or non-autonomous submissions are rejected
before movement for declared sequences. Direct scripts append rows as entered,
stop further commands at 64, and mark calls that cannot execute SKIPPED. There
is one producer: the registered autonomous callback. Direct-script calls are
synchronous only in the persistent owner; unmanaged async calls are still rejected.
`runSequence()` returns true for an accepted run with acknowledged zero-output
and idle while the same autonomous run remains enabled. This does not mean the
motion reached tolerance: timeout/fault outcomes remain visible, but Elims still
continues to release. False means rejection, cancellation/mode change or failed
stop ownership/acknowledgement. Lift completion/fault never gates drive or release;
there is no cross-subsystem health callback or wait-for-lift in this routine.

For retained Pose requests (not the current Point/Turn opener),
`target.heading` is the physical nose heading, even when `forwards=false`.
Pose selector 0/1 uses normal/alternate translation and moving-heading settings,
never stationary-turn presets. Center-distance and
final-heading settling windows are checked together; local windows reset on
leaving their bands. Shared Point/Turn exit behavior is unchanged. Pose retains
the requested maximum throughout, with no legacy near-target maximum rewrite.

Only the sequence start resets odometry. Targets remain in that frame after a
timeout; the next motion is not silently restaged. Request-array tuning sequences may continue
after timeout, following a stopped 500 ms pause while health and autonomous mode
are valid. New sequences default to Continue-on-timeout; explicit Abort remains
available. Continue also allows later steps after recorded motion faults when
mode, sensor health and output ownership still permit motion. Unusable feedback,
failed stop ownership or cancellation still stops the sequence; remaining steps
are explicitly SKIPPED. Request-array nominal exits include a
300 ms stopped observation period to record coast-down. The direct-call Elims
script has neither observation pause; it only waits for acknowledged stopped outputs.

Manual lab mode is currently selected: `motion_config::csvCaptureEnabled=false`.
This skips CSV buffer allocation and all logger/sampler tasks; results are kept
on the Brain only. Gains, 0.5/0.75-inch default translation bands, settle times,
and the 5-second test timeout are unchanged. Angular selector 0 also retains its
original gains and 1/3-degree exit bands for Turn 90 CW. Turn 180 CW explicitly
uses selector 3: P 1.59, I 0, D 11; exits 2 degrees/200 ms or 4 degrees/250 ms.
The default routine is a staged reverse Point/Turn route;
Forward 48 has no reverse or return leg. Forward observations and the
operator's current translation acceptance are saved in [motion benchmarks](motion-benchmarks.md).
The capture workflow below is deferred until the flag is enabled
and firmware rebuilt; starting the laptop collector cannot enable robot logging.

## Ownership, cancellation and result meaning

A persistent motion task owns synchronous calls and bounded acquisition of the
LemLib mutex. Scope cleanup releases that mutex on every acquired path, even if
cancelled before the first command. Background tasks do not borrow stack target
arguments. The competition callback submits and waits without owning shared
mutexes; deleting it cannot orphan the active motion lock.

A persistent output task is the sole nonzero drivetrain writer. Driver callbacks
publish the same split-stick inputs every 10 ms; the task runs the existing
LemLib arcade response. It checks mode, health, run generation and ownership at
5 ms intervals. Driver input older than 50 ms produces zero rather than replaying
an old stick command. Disabled/startup callbacks may also issue explicit zeros.
Run cancellation invalidates queued/active generations. Driver handoff requires
both idle worker and a zero acknowledgement for the cancelled generation within
250 ms. A failure inhibits drivetrain and cascade motor outputs until restart;
it must not be bypassed for motors. Enabled-driver B claw input remains serviced
because it has a separate pneumatic owner and cannot command the drivetrain.

Final motion pose is sampled after the output task acknowledges the stop request;
later coast movement is measured separately. The 5 ms output scheduling and
actual stop latency need physical testing; this is not instantaneous-stop proof.

The Brain RESULTS page opens automatically, shows eight compact rows per page and follows
the active row until PREV/NEXT is used. The bottom buttons browse rows 1-8,
9-16, 17-24 and onward; the page indicator shows the current/available pages.
Manual selection persists through completion/disable without automatic cycling.
A new run resets automatic following. Pages outside available results cannot be
selected; dynamic scripts expose later pages as their rows are registered.
These touch controls only change the display, never robot commands. Color meanings:

| Color | Meaning |
|---|---|
| Gray `--` | Pending |
| Blue `RUN` | Running |
| Green `GOOD` | Small settle, large settle or configured early exit |
| Yellow `TIMEOUT` | Timeout |
| Red `FAULT` | Sensor/execution fault, cancelled, or skipped |

Green is a software exit, not a surveyed physical accuracy pass. A complete CSV
archive may contain failed, cancelled, timed-out or skipped motions.

Compact rows show MOVE with target X/Y (inches), TURN with target heading
(degrees), or SWING with the locked LEFT/RIGHT side. Pose requests appear as
MOVE with X/Y; their final-heading constraint remains in the underlying request.
Elapsed time, detailed exit names, position/heading errors and derived claw
errors remain in MotionResult/optional logs, but are not displayed in the compact
table. FAULT is a broad unsuccessful-work label, not a sensor-fault diagnosis.
The simulation preview uses synthetic outcomes, not physical test evidence:
`python3 tools/preview_motion_results.py /absolute/output.png`. It compiles the
production row formatter and uses illustrative font rasterization on a 480x240
layout. New compact-display tests and the normal build pass; full discovery has
three pre-existing route-contract assertion failures against hand-edited Elims
guards/targets and swing arguments. No route changes are part of this UI update.

## Capture and radio behavior

Deferred: this section applies only with `motion_config::csvCaptureEnabled=true`
in downloaded firmware. Do not start the collector for the current manual test.

Run `python3 tools/collect_motion_tests.py` once before a session. It uses the
installed PROS Python transport; if the current Python lacks that package it
tries the interpreter declared by the installed `pros` executable. No cloud
service, SD card, USB hardcoding or extra plotting package is required.

The controller must be linked to the Brain. The PROS download-channel context
may switch the radio channel during capture; "read-only" means no robot
actuation/configuration commands, not an absence of communications state changes.
Cleanup restores the prior PROS pit-channel convention before closing USB.
Only one transaction owner accesses the controller system port, preventing RX/TX
responses from racing. Discovery considers both PROS system and user lists so
a simultaneously connected Brain does not hide the controller. Multiple
controllers require `--port` to disambiguate discovered devices.

The locally installed older PROS `user_fifo_write` is a no-op. The collector
detects that version and reports receive-only operation instead of pretending
requests were transmitted. Firmware automatically cycles all retained records,
so full collection/backfill does not require wireless TX. When a functioning
PROS TX implementation is available, only MTLIST/MTGET telemetry replay requests
are permitted. No MOVE, RUN, pose-reset, PID-change or mechanism protocol exists.

Controller-link transport correction: the first lab capture contained truncated
records and embedded framing bytes, rejected by CRC. Unpaced replay was an
unsafe transport assumption. The writer now sends at most 48 payload bytes per
50 ms (960 payload bytes/second), through direct driver writes rather than
buffered stdio. This bounds each COBS frame and leaves motion sampling at 100 Hz.
Large status manifests refresh every 30 seconds instead of flooding the link.
The throughput limit is conservative, not a measured radio guarantee; verify
complete hardware capture before considering this transport accepted.
At this ceiling a short motion may need a minute or more to transfer; a full
120-second text archive may take over an hour, and two such runs longer still.
The 100 Hz claim is RAM sampling rate, not live wireless delivery rate. Do not
start more runs than retained buffers allow before necessary evidence transfers.
Laptop report export still shares the polling thread; large-run CSV/SVG export
pauses remain a receive-gap risk to test. CRC replay prevents such gaps from
being silently called complete, but does not guarantee a completion deadline.

The collector assembles stdout/stderr separately, preserves received COBS bytes
in `received.cobs`, and resynchronizes only on a complete CRC-valid record. It
never removes garbage bytes to manufacture a valid measurement. Fragmented
packet and corruption-counter regressions cover the laptop path. A firmware
download/restart erases old untransferred RAM records, so the failed first run
cannot be declared complete or recovered by changing CSV formatting.
`run.json` records CRC/schema rejection and transport/framing-error counters
separately. These are observations of failed transmissions, not missing physical
measurements or fabricated replacements; replay can still yield a complete archive.
The two-byte one-character reader buffer accommodates the trailing NUL in the
[PROS 4.2.2 serial implementation](https://github.com/purduesigbots/pros/blob/4.2.2/src/system/dev/ser_driver.c).

Firmware captures core data at 100 Hz and motor/battery data at 10 Hz. Two
fixed-capacity 4 MiB buffers are allocated once from the reserved PROS heap:
static placement would overflow the hot-image region. Offset indices and final
outcomes are bounded separately. No allocation or serial formatting/writes occur
in the motion/sampling loops. Allocation failure or sample overflow marks loss,
never blocks control. Reserved outcomes survive sample-buffer exhaustion.

Slow wireless transfers can take substantially longer than the motion. Motion
logging continues into RAM while the low-priority writer transfers/cycles data.
Only the current and previous run are retained. A third run overwrites the
oldest robot buffer; laptop copies remain. Power loss/restart erases untransferred
RAM data. Keep the program powered until `run.json` says `complete: true` when
complete evidence is needed. Missing/dropped data stays explicitly incomplete.

To release the serial port before a normal PROS download:

```sh
python3 tools/collect_motion_tests.py --pause
# Download through the usual PROS workflow, after the collector releases USB.
python3 tools/collect_motion_tests.py --resume
```

The collector never kills another terminal or flashes anything. Port conflicts
produce a clear message and retry. Pause is a local file signal and affects only
capture, not the robot. Ctrl-C closes capture and preserves existing files.

## Files, units and graphs

Each firmware session/run receives its own directory under `logs/motion-tests`.
`latest/` and `latest.json` point to the newest observed run, not an older run
that finishes backfilling later. The session-wide `received.log` retains original
lines, including corrupt/nontelemetry output. Validated records are also saved
per run to allow collector restarts and offline regeneration:

```sh
python3 tools/collect_motion_tests.py --replay logs/motion-tests/received.log \
  --output build-host/replayed-motion-evidence
```

| File | Contents |
|---|---|
| samples.csv | IDs, actual firmware sample timestamps, pose, target, raw sensors, errors, requested commands and derived kinematics |
| motors.csv | Separately timestamped per-motor RPM, measured volts/amps/temperature and battery |
| motions.csv | Per-step actual exit branch, times, endpoint, configuration and summary metrics |
| run.json | Schema/build identity, seed, geometry, capture counters/completeness |
| records.json | Deduplicated protocol records for resuming/report reconstruction |
| received.cobs (session folder) | Original received encoded transport bytes for framing diagnosis |
| report.html / *.svg | Automatically refreshed results table and editable vector plots |

Firmware timestamps are milliseconds since program initialization; CSV elapsed
time is relative to run start. `imu_rotation_deg` is raw continuous IMU rotation;
`heading_deg` is scaled continuous LemLib heading. Pod values are signed sensor
degrees, not wheel revolutions or motor encoders. Commands are [-127,127], not
measured voltage. Motors.csv uses V/A/C/RPM. Motor encoder readings, especially
the 5.5W motors, never replace the two tracking-pod measurements.

Core sequence numbers and actual timestamps expose missing samples. Raw velocity
uses consecutive finite differences; filtered velocity uses a trailing 100 ms
position window. Acceleration differentiates that filtered velocity using actual
time. Invalid readings, nonconsecutive samples and gaps over 25 ms reset the
derivative window. Unknown startup derivatives are blank, not zero. Plots break
at invalid/gapped data, including raw trajectory and heading.

For each motion's starting heading h, progress = dx*sin(h)+dy*cos(h), and signed
sideways drift = dx*cos(h)-dy*sin(h). Reverse velocity remains negative. Point
summary heading error means starting heading minus final heading (drift); Turn/Pose
summary heading error is wrapped target minus final heading. The CSV labels this
distinction. Velocity/acceleration graphs use separate linear/angular panels to
avoid mixing units. All motion metrics derive from odometry estimates, not
independent ground truth. Ruler/field observations remain a separate evidence set.

## Verification and pending physical acceptance

Build with normal PROS Build / `make -j4`; run
`python3 -m unittest discover -s tests -p 'test_*.py'`.

Host tests execute the actual instrumented Point/Turn/Pose sources, PID, timers and
exit conditions using a fake clock/pose/output adapter. They cover each exit,
cancellation/reuse, pre-command cancellation, sensor/nonfinite faults and failed
acquisition. Pure tests cover request validation, generations, atomic publication,
CRC and the replay allowlist. Collector fixtures cover velocity/acceleration,
reverse/rotated/curved/stationary traces, gaps, corruption, deduplication, replay,
multiple sessions, incomplete archives, POSE metadata/export and transport cleanup/fallback.

Those fixtures are explicitly synthetic and are not robot performance results.
Host adapters do not establish real RTOS task-deletion timing, device API latency,
radio throughput, pneumatic safety, physical stop distance or motion accuracy.
Still pending: measure sampling overruns/timing margin, repeated disable/re-enable,
driver handoff, physical endpoint accuracy, Brain readability and complete
controller-wireless transfer/backfill. No automatic flash/commit/push.

Existing LemLib/team license/source credits remain. This test framework and
outside suggestions require student understanding/adaptation; no physical trials,
participants, dates or student conclusions have been fabricated.

## Imported AWP branch integration

The operator's current `elims()` adapts the route from team commit `b579803`
("three pin two goal kind of working"). After restoring the first Codex-compatible
import, the operator coarse-tuned the current route. Earlier operator edits remain
recoverable in commit `c85c723`. Route targets, speed floors, lift targets and
timeouts are retained as authored; this label is not independent accuracy evidence.
`soloAWP()` shares that body so the Solo
AWP selector no longer invokes an empty placeholder. Both slots execute through
the persistent autonomous worker, with log seed `(-6.375, -14.5, 180)` matching the
route's explicit odometry reset. The default remains the existing Elims slot.
The remote branch's setup-jig/ZERO behavior is not imported.

`turnToPoint()` uses the team's adapter from that commit: calculate the bearing
from current odometry, add 180 degrees for a reverse approach, then delegate to
the owned `turnToHeading()` controller. This removes the old competing direct
motor writer and temporary asynchronous task. Direction, PID selector, command
limits, timeout and early-exit range pass through; existing PID gains are unchanged.
The adapter re-aims: `turnToHeading()` recomputes the bearing to the point from
the live pose every loop (`TurnToHeadingParams::aimAtPoint`), so a chained turn
that starts while the robot is still rolling ends facing the point, not where
the point was at the start. The starting bearing is what the request/RESULTS
row records; aimed rows read `TURN to (x, y)` / `back to (x, y)`.

Host regressions verify that the log seed matches the current route and exercise
cardinal/reverse bearings, selector forwarding, timeout,
cancellation, invalid feedback and output ownership. No distance reset, secondary
distance odometry, setup UI, driver behavior or mechanism calibration is enabled
or changed by this adaptation. Physical route accuracy/clearance and match-time
completion remain unverified on this branch; compilation is not physical acceptance.

Route waits retain their nominal durations but check autonomous ownership every
10 ms; pneumatic writes also check ownership so disable/cancellation cannot leave
a delayed claw action executing in driver control. This is not physical jaw feedback.
The operator explicitly confirmed keeping the imported 3.5-inch pickup targets,
despite our configured 6-inch bottom reference. They are intentional commands,
not new calibration measurements; no physical clearance validation is claimed.
Timeout budgets are not predicted physical durations: motions can exit sooner,
but completion within match autonomous remains unverified on this branch.

## Mid-motion actions (`motiontest::whenWithin`)

Route calls block until the motion ends, so a claw or lift command written
after `moveToPoint` runs only after the robot has settled. To act *during*
the approach, arm a one-shot hook right before the move:

```cpp
motiontest::whenWithin(3, [] { manualClaw.close(); }); // fires once remaining distance <= 3 in
chassis.moveToPoint(19.25, 22.25, 1500, {.forwards = false, .minSpeed = 5, .earlyExitRange = 2});
```

`moveToPoint` and `moveToPose` report the live distance to target every loop;
the first time it is within the armed distance the action runs on the motion
worker and the hook clears. It also clears when the motion ends and at the
start of every routine, so an un-fired hook never carries over. Only the most
recent `whenWithin` counts, and the action must be a capture-less lambda or a
plain function that returns quickly (claw, `moveToHeight`), never a
blocking motion. Covered by `tests/motion_control_tests.cpp`.

## Timed actions during a motion (`motiontest::after`)

Route calls block until the motion ends, so `pros::delay(200); manualClaw.open();`
written after a move fires 200 ms after the move *finishes*. To fire it 200 ms
after the move *starts*, arm it before the move:

```cpp
motiontest::after(200, [] { manualClaw.open(); });
motiontest::after(450, [] { togglePistons.deploy(); });
chassis.moveToPoint(18, -2, 400, {.forwards = false, .minSpeed = 65});
```

The runner's 5 ms output task fires due actions while autonomous is enabled, so
this works inside turns and swings as well as point moves. Up to 8 may be
pending; `after()` returns false when all slots are in use. Pending actions are
dropped at the start and end of every routine and when driver control takes
over, so nothing can fire late into driver. Same action rules as `whenWithin`:
capture-less lambda or plain function, quick, never a blocking motion. Covered
by `tests/motion_control_tests.cpp`.

## Claw during a motion (`manualClaw.openIn` / `closeIn`)

The shorthand for the most common case. Before:

```cpp
chassis.moveToPoint(22, -1, 650, {.forwards = false, .minSpeed = 15, .earlyExitRange = 1});
pros::delay(350);
manualClaw.open();      // 350 ms after the move ENDS
```

After:

```cpp
manualClaw.openIn(350); // 350 ms after the move STARTS, while it is still driving
chassis.moveToPoint(22, -1, 650, {.forwards = false, .minSpeed = 15, .earlyExitRange = 1});
```

`closeIn(ms)` is the same for closing. One pending command at a time; a new
call replaces it. The runner's 5 ms output task fires it while autonomous is
enabled (turns and swings included). Driver entry and routine start/end cancel
anything pending. Covered by `tests/driver_claw_tests.cpp`.

## Async routes (`motiontest::asyncMotions(true)`)

By default a chassis call in a route returns when the motion ends. Put this as
the first line of a route to get LemLib's usual behaviour instead:

```cpp
void fourPinStack() {
    motiontest::asyncMotions(true);
    chassis.moveToPoint(22, -1, 750, {.forwards = false, .minSpeed = 15}); // returns at once
    pros::delay(150);                 // runs while the robot drives
    cascade_bringup::stop(); cascade_bringup::moveToHeight(5.5);
    pros::delay(450);
    manualClaw.open();                // 600 ms after the move started
    chassis.moveToPoint(11, -8, 1500, {...}); // waits for the first move to finish, then starts
```

`chassis.waitUntil(inches)` and `chassis.waitUntilDone()` wait as in LemLib.
Under the hood the route runs on its own task and the motion worker executes
the requests it posts, one at a time; the flag resets every run, so routes
without the line (Enoch's) behave exactly as before. When the run is
cancelled or autonomous ends, the route task is stopped so no late claw,
piston or lift command can fire into disabled or driver.

## Driver skills auto-start (`DRIVER_SKILLS_AUTON`)

`include/robot/competition.hpp` names a routine (default "Four Pin"). Under a
field, if no autonomous period has run this power cycle, driver control starts
by running it once. Press **A** to cancel and take over after the motion
worker stops; the same handoff happens automatically at route completion.
The opener cannot continue after field disable or field disconnection.
Without a field it does not auto-start; **X** in driver starts it once for
practice. Normal match driver control does not replay the route after an
autonomous period. Set it to "" to turn the behaviour off.
