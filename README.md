# 8275K — V5RC Override (2026-27)

PROS 4.2.2 + a team-customized [LemLib](https://github.com/LemLib/LemLib) 0.5.2
(MIT licensed — see `LICENSE`). Ported from the Push Back codebase on
2026-08-08; the final Push Back code is preserved in the first git commit.

## Layout

### Current integration: team application, rebuilt hardware

The active branch is `codex/team-aligned-hardware`, based on team commit
`e205ee5` from `claude/loving-babbage-qbr5b6`. The complete pre-integration
working state (including experimental EKF, simulators, old mechanism code,
tests and documentation) is saved locally at `89ee2da` on
`codex/pre-team-integration`. The hardware checkpoint has been pushed; the new
shadow-EKF work is local and has not been flashed.

The normal PROS Build now uses the team's `src/main.cpp`, `src/autons.cpp`,
LemLib implementation, UI, telemetry, distance tracker and wall-reset framework.
The PID math and gains are retained; the two active motion paths now have
reviewed execution/exit instrumentation and explicit ownership. Default
straight gains are P=4.1/D=4, and default turn gains are P=1.09/D=4; they are
starting settings, not newly validated performance on the rebuilt robot.

Today's hardware overrides take precedence:

| Device | Current configuration |
| --- | --- |
| Left drive front / middle / back | P1 / P4 / P3, all reversed |
| Right drive front / middle / back | P7 / P9 / P8, all forward |
| IMU | P2 |
| Vertical / horizontal pods | P6 / P5 |
| Cascade | P11 green/200 RPM FWD; P12 red/100 RPM REV; P21 red/100 RPM FWD |
| Cascade input-shaft encoder | P10, continuous rotation |
| Wall distance sensors | Ports and geometry unconfirmed; disabled slots |
| Manual pneumatic claw | Brain three-wire H; closed at program startup (H=false) |
| Intake / wrist | Not initialized or controlled |

Driver sticks remain left Y forward/back, right X turn, with the same LemLib
curves, deadband, full output and coast response. All three cascade motors run
together at independently signed 12 V with L1/L2. Both held or released means
zero/coast. Directions are compile-time settings; B no longer reverses motors.
B toggles the manual claw once per press outside the Y macro. Y returns the
cascade to its starting height with the claw open. A/X/R1/R2/d-pad shortcuts are
inactive and available for future macros.
X no longer captures diagnostics, and the cascade CSV writer task is removed.
The controller LCD keeps height above floor in inches and `Angle` (continuous
P10 degrees since startup). Its third row alternates raw LemLib odometry X/Y
(inches) and continuous heading (degrees), or `ODOM UNAVAILABLE` when inputs are
not healthy. It does not show EKF or extrapolated future position. Cascade
reference health remains on the Brain.
The angle is not normalized to 0-360. Rows refresh every approximately
300 ms; unavailable readings say `UNKNOWN` rather than showing stale numbers.
The remote B/Y/X odometry hotkeys and controller DOWN-to-run shortcut are not
restored. Brain touch selection remains available, but motion is gated.

### Manual claw and shared subsystem layout

The active hardware adapters live together in `include/subsystems/` and
`src/subsystems/`: cascade adapter/configuration and the new `robot::subsystems::Claw`
class. The cascade namespace/API and pure estimator/manual controller are
unchanged. Legacy wrist/claw automation remains excluded from the build.

`Claw` exclusively owns Brain three-wire H. Its configurable initial polarity
is false = closed and true = open, corrected after the operator observed opening
while the program ran and closing with the program off. Construction sets
the closed value; `initialize()` ensures startup-closed idempotently, and repeated
calls do not change its retained state. `open()`, `close()`, `toggle()` and `position()` expose
the mechanism interface. Position is a command, not sensed jaw confirmation.
There is no distance sensor, automatic capture, cooldown or claw background task.
Elims releases after an acknowledged-stopped drive attempt, including timeout/fault; the Y
return-to-bottom macro can also request opening. First B after startup opens H.

B rising edges are processed in the 10 ms driver loop independently of driving
and drive diagnostics. Holding B never repeats. Driver entry consumes an
already-held B, so it must be released and pressed again; inactive presses do
not queue. Disable, autonomous entry/exit and driver exit retain the last valve
command. Restarting the program commands the claw closed. The CASCADE Brain tab
shows the commanded claw state; the controller's height/angle feed is retained.
During Y, B edges are consumed without toggling, so the claw cannot
close during travel or execute a queued toggle afterward. After Y finishes or
is cancelled, a fresh B press resumes toggling.

Physically verify the corrected valve polarity before acceptance: B must alternate
open and closed. Retaining the command during disable does not remove
stored pneumatic energy. Keep hands clear; no software jaw-arrival or air-pressure
confirmation exists. Manual claw tests use a host-only valve fake, not hardware.

### Y: return cascade to starting height

A new Y press opens claw H before sending macro lift voltage and returns the
cascade to 6 inches using the live compensated estimator. Driving stays usable.
The claw remains open during travel and is left open at the end; no piston travel
delay or arrival confirmation is assumed. Down remains unassigned. Y held when
driver control begins, or pressed during an active macro/drive diagnostic, is
consumed without queuing or restarting the timeout.

The nonblocking controller uses 12 V toward the target, reducing to a provisional
3 V within 3 inches. It stops at the first estimate in the 5.5–6.5-inch band,
without settling or reverse corrections. A starting estimate below 5.5 inches
requests upward motion; one already within the band completes without motion.
The adapter applies the same individual motor reversals as manual control. L1
or L2 cancels Y immediately and resumes existing manual control, taking priority
over simultaneous Y. Both lift buttons cancel and command zero. Manual control
remains independent of encoder health and has no new height limits.

A 10-second timeout, invalid/lost encoder reference or feedback older than 100 ms
stops automatic motor commands. Disable, autonomous entry, driver exit and drive
diagnostics cancel the macro; it never resumes automatically. Existing motor
coast behavior is preserved: zero voltage does not promise mechanical holding.
The Brain reports return status. Skipping the tolerance band by crossing the
target stops with `OVERSHOT`, not `COMPLETE`. Normal completion is an estimator
threshold event; coast-down can still change the final physical height.

Test from several safe starting heights, measure the final height after stopping,
and require actual error within ±0.5 inch before accepting this macro. Verify
L1/L2 takeover, Y/B held-button behavior, disable, sensor loss and timeout. Confirm
positive voltage raises and negative lowers before a sustained trial. Stop
immediately if direction is wrong or the mechanism binds. Voltages and approach
distance are configurable in the cascade subsystem configuration; physical
accuracy, stopping distance and piston operation are not established by host tests.

### Cascade calibration

The read-only CASCADE tab opens at startup. Assuming fully down with taut string,
the adapter explicitly resets P10's continuous position to zero once per program
run. A failed reset is retried while the reference remains pending; the first
valid sample after a successful reset establishes the estimator's software
bottom reference. Sampling resumes on the next tick rather than reading the
reset tick's cached frame. After zeroing, disconnect/reconnect does not reset
the encoder or restore a lost reference. The Brain reports raw
continuous input rotation, relative input rotation and output-equivalent
rotation = relative input / 2. Height uses the initial two-point measurement
below, with a retained 2-inch string-slack/mechanical-play allowance and no reversal-backlash
model. Encoder faults invalidate diagnostics, not manual control;
lost references require restarting fully down. No manual height limits run;
Y's automatic target is the configured starting height.

The operator reported P10 readings of 255.8 and 1598.4 degrees at heights of
6 and 38 inches. This gives 1342.6 input degrees for 32 inches, or
`height_in = 6 + relative_input_deg * 32 / 1342.6`. The empirical scale already
includes the gearing; the output-equivalent `/2` is only a separate diagnostic.
The physical reference point was not named in this report: use the same point
for all checks and confirm its identity before defining future height macros.
This is a two-point linear fit, not a validated accuracy claim. Check intermediate
heights, return-to-bottom and repeated raising/lowering before accepting it.

After the operator reported estimates about 2 inches high while raised, a
2-inch compensation was tested. The operator reported that it worked and asked
to retain it permanently, attributing the lost travel to string slack and
cascade mechanical play (slop). It is now the default configuration, not a
temporary experiment. This is a combined empirical allowance; the separate
contributions of slack, play or string stretch have not been measured.
For nonnegative travel the displayed model is now
`height_in = 6 + max(0, relative_input_deg * 32 / 1342.6 - 2)`.
This keeps startup at 6 inches and deducts 2 inches once travel exceeds the
allowance (approximately 83.9 input degrees). It applies equally on ascent and
descent; reversing does not introduce another allowance. Negative debug travel
below the startup reference remains signed and uncompensated. Encoder degrees
and manual motor commands are unchanged. The successful operator check supports
retaining the correction, but no numerical accuracy or repeatability results
were supplied. Verify macro target heights physically and recalibrate after
string, tension, rigging or cascade changes. `extensionCompensationIn` remains
configurable for future recalibration; its current default is 2 inches.

The reported starting value was labeled "Input change from startup", although
that relative value should start at zero. Subtracting the two readings gives
the scale without resolving which row was observed. Previously the adapter only
used a software zero, and the controller also exposed the stored raw position.
It now resets the device position at startup and removes that controller row.
Do not hard-code 255.8 degrees as a permanent zero. On the next run, check that
**Angle** is zero and height is 6 inches while fully down.

## Motion ownership and raw odometry

**No autonomous routine runs during initialization or driver control.**
The startup spin experiment, its registry entry, buffered spin recorder and
Brain touch RUN launcher have been removed. There is no controller diagnostic
route shortcut. Driver drive commands come from split-stick arcade only.
The existing L1/L2 cascade controls, B manual claw and Y cascade return remain.

Only `autonomous()` dispatches a selected route; `runRoutine()` also rejects
disabled or non-autonomous mode. Selection alone never starts motion. Default
autonomous is **Elims Opener** in `elims()`: H defaults closed around the preload;
start positioning the cascade at 10 inches while reversing toward the first
Jerry (73) endpoint. `elims()` now uses visible direct `chassis.moveToPoint`
and `chassis.turnToHeading` calls, not a pose move or request array:
seed `(-6.75,-63.75,180°)`, reverse to `(-6.75,-60)`, turn to `145.4915°`,
reverse to `(-15,-48)`, then turn to `90°` and release. The rear claw is
9 inches behind the center, so its desired endpoint is `(-24,-48)`.
All four motions have maximum output 127; timeouts are 1500/1500/2500/1500 ms.
Existing normal selector 0 is used; no angle-based gain switching or new PID
values. Controllers still slow to stop accurately; 127 is not constant voltage.
There are no artificial inter-step observation pauses in this direct-call route.
The 180-degree preset uses P=1.59/I=0/D=11, with exits 2 degrees/200 ms or
4 degrees/250 ms. Turn 90 CW remains on selector 0, P=1.09/I=0/D=4, with its
original exits of 1 degree/100 ms or 3 degrees/200 ms. No PID values were changed.
**Forward 48**, **Turn 90 CW**, **Turn 135 CW** and **Turn 180 CW** remain separately
available benchmarks. Turn 135 CW uses selector 2 (P=1.69/I=0/D=11); the operator
reported that trial was good without specifying a numerical error.
The 45/135 presets retain exits 2 degrees/200 ms or 4 degrees/250 ms; no gain values changed.
Normal maximum output is 127; translation gains remain P=4.1/I=0/D=4. Default translation
exit bands are 1 inch for 100 ms or 3 inches for 300 ms. Completion is based
on odometry, not a guarantee of physical accuracy. Near-target PID corrections can reverse.
The opener opens H after the accepted approach has stopped, even on timeout or
motion fault. Lift outcomes are report-only and cannot gate drive/release.
Disable/cancel or unsafe stop ownership still prevents further actuation.
Startup defaults closed; B still toggles normally.
It stages at the endpoints and turns rather than following a continuous curve.
The deferred 45-degree short-turn test remains in
source but is no longer registered. A persistent worker owns
the synchronous motion; a separate persistent output owner checks mode, health
and run generation before issuing any nonzero drivetrain command. Select
**None** for no autonomous movement. The Brain automatically opens RESULTS.

Current lab build uses manual observation: `motion_config::csvCaptureEnabled`
is false. No CSV buffer allocation, sampling task, serial reader, or replay
writer starts; the Brain RESULTS page remains available. Logging tools and
earlier captures are preserved for later use. The opener is reverse-oriented;
the retained Forward 48 benchmark still has no reverse leg.
[Saved motion benchmarks](docs/motion-benchmarks.md) distinguish operator
measurements from odometry outcomes. Translation is accepted for now; the
90-degree turn had no visible endpoint error in the operator's reported trial.
The 180-degree selector-3 trial had approximately 1 degree of visually estimated
overshoot, improved from approximately 5 degrees with selector 0. No further
gains or tolerances were changed after that observation.
Other legacy/example registry entries remain blocked for this milestone.
Changing to enabled autonomous mode now starts the selected routine; startup
and driver control still cannot launch it.

The supported Point, Turn and Pose paths do not acquire a long-lived lock in a
deletable competition callback. Acquisition and driver handoff are bounded to
250 ms; cancellation leaves the persistent worker to release its own lock.
Handoff waits for a generation-specific motor-zero acknowledgement. A failed
handoff latches driver inhibition until restart, rather than allowing competing
owners. RTOS/motor stop timing and repeated disable/re-enable remain physical
acceptance tests; host checks alone are not proof of safety.

[Jerry (73) route and physical acceptance checklist](docs/elims-path73.md).
The prior [Jerry (72) pose approach](docs/elims-opener.md) is a historical record,
not the current routine. Point's near-target maximum rewrite is removed, so
Forward 48's previous physical acceptance does not establish this new output
profile even though gains/exit bands are unchanged. Retest stopping/clearance.
The simultaneous lift step reuses the 6-inch bottom, measured scale and 2-inch
compensation. It stops within the existing 0.5-inch tolerance; faults, overshoot
or timeout stop only the lift and appear on RESULTS without stopping healthy drive.
Motor coast is unchanged, so physical lift
droop/clearance during the drive still needs verification. No new selector case
or reverse-motion helper is added.

Deferred CSV workflow (only after setting `motion_config::csvCaptureEnabled=true`
and rebuilding firmware): start automatic evidence capture once per session:

```sh
python3 tools/collect_motion_tests.py
```

Controller USB is discovered automatically. Full CSVs and editable SVG graphs
appear under `logs/motion-tests/latest/`; `run.json` states whether the archive
is complete. No terminal copying or per-run save input is required. See
[motion-testing guide](docs/motion-testing.md) for schemas, backfill limits,
pause/resume for downloads, test authoring and physical validation.

Raw two-pod + IMU tracking starts when healthy, using the measured offsets of
-0.95 in vertical and -0.8 in horizontal, 1.99-inch pod wheels, and reversed horizontal P5.
The operator accepted this odometry configuration for autonomous PID testing;
translation/turn performance still requires validation. Tracking and screen
updates cannot command motors. Wall-sensor ports remain zero and wall geometry
unvalidated; this test does not use distance resets or EKF.

All `src/skills/` code is excluded from firmware. The experimental EKF source
is retained offline for reference only: no shadow task, EKF pose or simulator is
active. No PID gains, odometry equations, pod configuration or mechanism behavior
are retuned by this evidence workflow.

The user reported an injury caused by the prior standalone/driver-start spin.
That driver-mode launch was incorrect and is removed, not merely disabled by
a configurable flag. Build/source/symbol checks verify the removed paths are
absent; they do not establish physical safety. Keep the old Brain program stopped.
Do not approach an enabled robot or treat rebuilding as updating its firmware.
Download manually only after identifying the correct project and stopping the
old program. No automatic flash, commit or push was performed.

Startup, disable, autonomous entry/exit and driver exit zero the drive and
cascade, without changing the claw command. Each mechanism has a single owner
in `src/subsystems/`; no old wrist/claw owner is linked. `make print-drive-sources` lists the exact source
allowlist. Build with normal PROS Build / `make`, then verify with
`python3 -m unittest discover -s tests -p 'test_*.py'`. Host checks cover hardware, navigation
gates, fixed all-three commands, B claw toggling, Y return-home and claw-open priority,
valve polarity/mode retention,
encoder references, firmware isolation and exact
preservation of the team LemLib sources.

Build success is not direction, geometry or clearance validation. Check the
three motors cooperate with brief commands, and stop immediately on binding.
The operator must stop before mechanical limits. Physical navigation and height
accuracy/repeatability validation remain pending. Existing team/LemLib MIT credits are retained;
hardware integration is AI-assisted and must be reviewed/tested by students.

### Team baseline reference (navigation/calibration still pending above)

```
include/robot/ + src/robot/     the season-specific layer
  config.hpp                    EVERY port, dimension, sensor mount, filter gain
  field.hpp                     Override field model (walls, Toggles, Goals, Loaders)
  wall_localizer.*              distance reading -> validated absolute X/Y observation
  distance_odom.*               Kalman wall-tracker (odometry WITHOUT pods)
  screen_ui.*                   SELECT / PREMATCH / MOTORS / COMPARE brain-screen tabs
  lift.*                        cascade height presets for autons (heights in config.hpp)
  telemetry.*                   run logger -> laptop (`pros terminal`), every routine
src/autons.cpp                  auton routines + the selector registry
src/main.cpp                    devices, PID settings, competition callbacks
*lemlib/                        the motion library (customized 0.5.2)
```

Conventions at existing APIs: inches + degrees (the pure Skills EKF uses radians), field origin at center (+X east,
+Y north), heading 0 = north, clockwise positive. One coordinate system for
match autons AND skills — the old skills-vs-match reset split is gone.

## Localization estimates (hardware calibration still pending)

1. **Pods (LemLib)** — vertical + horizontal tracking wheels + IMU. Drives all
   motion control, exactly like last season.
2. **`distanceOdom` (experimental)** — IMU + drive encoders dead reckoning,
   corrected continuously by the 4 wall-facing distance sensors through a
   per-axis Kalman filter. Never controls the robot; it runs in parallel so it
   can be judged against the pods.
3. **Skills shadow EKF** — tracking pods + IMU increments, with nonlinear wall
   range corrections when configured. Reports only to the controller screen;
   does not feed either existing estimator or the motion controllers. See
   [algorithm and validation notes](docs/skills-shadow-ekf.md).

Readings are validated against the Override field model before they touch the
filter: range/confidence gates, beam-incidence limit, and rejection of beams
that would land on a **Toggle** (triangular prisms centered on every wall,
~1.8" proud — a naive wall reset there is silently ~1.8" off), a **Loader**,
or pass through a **Goal** footprint below goal height.

### Running the comparison

1. PREMATCH tab: verdict bar says GO.
2. Place the robot at a known pose (corner jig is ideal) and run the
   **Compare Drive** auton — or just drive in opcontrol.
3. COMPARE tab: cyan = pods, orange = distance odom, with trails on the field
   map. `delta` is the live disagreement; `max`/`rms` accumulate since the
   last reset. Per-sensor rows show the last reading or why it was rejected
   (`TOG` toggle, `GOAL` goal shadow, `ANG` too oblique, `OUT` outlier gate,
   `RNG`/`CONF`/`N/A` sensor-level) plus its acceptance percentage.
4. Brain touch buttons: `SYNC` restarts both from the same pose, `RST` clears
   stats, and `SNAP` freezes numbers to write down. The baseline's B/Y/X and
   d-pad controller shortcuts are disabled in the current integration. The
   controller LCD is dedicated to cascade height and encoder readings.

Judge with: divergence after a repeatable route, snapshot error vs a measured
physical pose, and per-sensor acceptance rates (a starved filter can't win).

## Wall resets in autons

The old `resetPositionLeft/Right/Front` x `Always` x `Skills` matrix is one
call now, used while (near-)stationary:

```cpp
wallloc::resetFromWalls();                                   // all sensors
wallloc::resetFromWalls(wallloc::maskOf(cfg::DS_BACK)
                        | wallloc::maskOf(cfg::DS_LEFT));    // specific ones
```

It medians 5 samples per sensor, fuses agreeing sensors per axis, and never
touches heading. `distanceOdom.snapToWalls()` does the same for the tracker.

## Match setup: ZERO on the SELECT tab

Put the robot in the setup jig (its reference corner on the field origin,
facing 180), press **ZERO**, then push it to the real starting spot. The pose
is tracked while you push, the right column shows live X / Y / heading, and
the selected routine starts from that tracked pose instead of its own seed.
One ZERO is good for one run. `cfg::SETUP_CENTER_X/Y` are where the tracking
center sits while in the jig — measure them.

Without a field or competition switch, hold **RUN** on the SELECT tab for one
second: the brain runs the selected routine exactly as the field would (same
`autonomous()` callback, same motion ownership and lift gating; see
`robot/mode.hpp`), then hands control back to the driver. **STOP** cancels.
With a field connected the button is inactive and the field starts the match.

## Before first drive — VERIFY checklist

- [ ] Motor/pod reversal signs in `config.hpp` on first drive (ports are the
      real Override wiring; see the FIRST-DRIVE and POD DIRECTION comments).
- [ ] Distance sensor mount x/y/angle/height (measure to the lens).
- [ ] Track width and pod offsets on the new drivetrain, then re-check PID
      in `main.cpp` (lateral/angular were measured 2026-08-08; heading is
      still a Push Back carry-over).
- [ ] `field.hpp` items marked VERIFY on a real field: goal positions, loader
      spans, toggle band heights. Wrong entries show up as bogus
      rejects/accepts on the COMPARE sensor rows.
- [ ] Rule check after the **Sept 3, 2026 manual update** — AWP criteria
      (SC8) get harder for Worlds-qualifying events.

## Build

`pros make` / VS Code PROS extension. Note: the Homebrew `arm-none-eabi-gcc`
(10.x) is too old for this kernel's `gnu++26`; the PROS extension's bundled
toolchain (14.x) is what works.
