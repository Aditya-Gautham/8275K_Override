# 8275K autonomous rehearsal simulator

Host-only 3D preview of the team's autonomous code and a separate Driver practice
space. Driver can read a USB gamepad in Chrome. The simulator never uploads,
commands a Brain, changes robot calibration, or runs in the PROS firmware.

## Launch

From the PROS repository:

```sh
python3 tools/auton_sim.py
python3 tools/auton_sim.py --routine progSkills --preset skills
```

Opens `http://127.0.0.1:8766` in the default browser. To open it in Codex yourself
instead, add `--no-browser`. Ctrl+C stops the server. It binds **only loopback**.

Requirements: Python 3.9+, a C++20 compiler (`clang++` or `g++`), Node 22+.
Dependencies have been installed on this workstation. On another workstation:

```sh
cd tools/auton_sim
npm ci --ignore-scripts --no-audit --no-fund
cd ../..
python3 tools/auton_sim.py
```

After setup the app uses only local assets, including Three.js and Rapier.
There is no cloud service, CDN at runtime, serial transport, or live robot connection.
If the browser cannot create a WebGL context, the field automatically uses a
labeled Canvas 2D top-down view. It replays the same saved positions, headings,
timestamps and mechanism states; it does not change the simulation. Playback,
scrubbing, route/code, metrics, rebuild and Real Playback labeling remain usable.
The 2D robot/piece symbols are not CAD collision geometry; recorded blocking
contacts still display in 2D. The ignored-overlap preview,
orbit/side views and simulator video recording are unavailable in that mode.
Browsers with working WebGL retain the original 3D renderer.
The first compile takes a few seconds; subsequent runs reuse a content-hashed host
build. The selected auton, compiled headers, and motion sources affect the hash.
Restart an already-running server after updating these files, then rebuild the
run to load the new assisted-claw settings and host adapter.

## Route selection

### Combined Four Pin → Prog Skills

```sh
python3 tools/auton_sim.py --routine progSkills --preset skills
```

The host compiles the current `progSkills()` and its locally defined callees,
including `runFourPinSkillsOpener()` and `fourPinStack()`. Boolean returns,
arguments, conditionals, and waits execute as C++, not as a flattened waypoint
list. The opener uses asynchronous motion; its helper drains the last drive
request and restores synchronous calls before Skills continues. All calls share
one simulated pose, clock, cascade, and claw. The handoff does not seed a second
pose or substitute the opener's requested endpoint for its actual result.

Select Prog Skills and **Simulate** after editing the route. Existing playback is
a saved run, not a live view of the source. Definitions and motion calls inside
helpers retain their original source-line links. No robot source edit is needed
to simulate this calling convention.

The interactive studio starts with **Fixed field** response and **Fit start inside walls**.
For example, the nested `fourPinStack()` seed (7.8, −14.5, 215°) with a −48 in
field offset intersects the south wall. The simulator projects the registered
chassis and aligner vertices and fits only the starting center just inside the
perimeter (0.03 in margin; maximum shift 6 in). No target, heading, later
odometry reset or robot source is edited. The signed adjustment appears in
**Telemetry → Collisions** and in the exported `config.startFit` (dx/dy in inches).
Uncheck **Fit start** and simulate to test the exact authored pose. Goal and
loader conflicts still fail visibly. Do not interpret a fitted start as proof
of physical clearance.

Use **Route** to frame the driven trace. Teal shows the full simulated chassis
path, lime the traveled portion, and white arrows the direction of travel.
All physical samples are retained except identical consecutive positions;
the displayed trail never draws a segment across an odometry-only reset.
Opening **Collisions** reveals red marks under the timeline for recorded contacts. **Next contact**
cycles through impacts, grouping consecutive hits on the same obstacle within
100 ms. The export retains individual substep events. **Issues** groups a timeout
and its contact context together and also reports failed or incomplete runs.

Nested-call regressions (including the current combined route):

```sh
python3 -m unittest discover -s tools/auton_sim/tests -p 'test_function_calls.py'
```

### Pure Pursuit Benchmark

```sh
python3 tools/auton_sim.py --routine purePursuitBenchmark --port 8767
```

Or select **Pure Pursuit Benchmark** in the routine dropdown and rebuild.
Restart an existing server after this update so its Python runner includes path
assets. Both 3D and 2D playback use field-centered coordinates for this benchmark
(Y offset 0), and restore the existing -48-inch route frame for Skills/match routes.

The benchmark imports `static/pure_pursuit_benchmark.txt` from Jerry export (9).
It starts at (-53, -60.5, 90), turns to 45°, then calls
`chassis.follow(asset, 15, 4000, true)`. The endpoint is the first zero-speed
sample, not the trailing lookahead extension. The timeout is a ceiling, not
a requested duration. No mechanism actions are added.
The simulator compiles the same pursuit controller as the robot and embeds exact
asset bytes; changing either invalidates its build cache.

The first zero-speed sample, (0, -60.5), is the terminal sample. Later
zero-speed points extend lookahead geometry only. Completion remains LemLib's
nearest-terminal-sample exit, **not** guaranteed endpoint/heading settling.
The third CSV column is motor-command speed, not heading; the 180-degree Jerry
end marker is not a final-heading command. Simulation timing and accuracy remain
illustrative rather than physical acceptance. LemLib/Dawgma credits remain in
the pursuit sources and the existing LemLib MIT license is unchanged.

Validate a future export without changing anything:

```sh
python3 tools/import_jerry_path.py '/path/to/path.jerryio.txt' --check
```

### Custom local route

```sh
python3 tools/auton_sim.py --source /absolute/path/my_autons.cpp --routine myAuton
```

This compiles **trusted local C++**, not arbitrary downloaded code. The extractor
selects a no-argument `void` function and its locally defined helper functions,
preserving loops, branches, capture-less hooks, parameters and source line numbers.
Comments are not executed. It does not compile the original hardware includes.
Global dependencies or unimplemented APIs produce a compiler error rather than a
fabricated result. Selecting another routine in the UI rereads that source file.

Examples (kept outside robot `src/`):

```sh
python3 tools/auton_sim.py --source tools/auton_sim/examples/sandbox.cpp --routine pickupDemo --preset sandbox --settings tools/auton_sim/examples/sandbox-settings.json
```

The sample settings put the fixture in the field-center frame, with no preload.
`--headless` writes the run without starting a server. `--port 8767` changes the
local port if another tool is already using 8766.

## Real Playback: label a robot video

Open **Video** to enter Real Playback. Choose an MP4/WebM (or another format
your browser can decode). The file stays local; the app does not upload, copy,
or store the video. If a phone MOV will not decode, export H.264 MP4 first.

1. Check that the routine/source shown matches the code used in the recording.
   The move list comes from the loaded simulation, not a guessed video sequence.
2. Select a move, pause at its first visible movement, and click **Mark Start**.
3. Pause at the end of that move and click **Mark End & Next**. Use the timeline,
   playback speed, or ±0.05-second buttons to inspect the boundary. Time steps are
   not guaranteed to be exact video frames, especially with variable-frame-rate clips.
4. Review the simulated duration, real duration, real-minus-sim difference and
   configured timeout. Use **Previous move**, editable timestamps and **Undo last
   edit** to correct marks. If a move cannot be identified, choose **Not visible /
   skip**; its real duration remains unknown. Marks cannot overlap or run backwards.
5. **Download labels JSON** preserves the video metadata, simulator snapshot and
   annotations. **Download comparison CSV** provides one row per motion. Share
   the labels plus the original video for analysis. Import the JSON and select the
   same video to resume on another browser/computer.

Labels autosave in this browser, but download a copy before clearing browser data.
The video must be chosen again after reload. **Use current sim / new trial** starts
an empty label set; save the previous trial first. Rebuilding the simulator does
not silently reassign marks to a new route: a notice identifies a different run.
Filename, byte size, modification timestamp and duration identify a clip; this is
not cryptographic proof that a file is unchanged. Each export is one trial.

Marks represent observed motion, not measured firmware start/exit timestamps.
Controller settling, coasting, pauses and chained transitions can differ. The
observed outcome defaults to **Unknown**; only mark timeout/fault if confirmed by
telemetry. Compare several successful trials and allow margin before changing
timeouts. No timeout suggestions, robot-code edits or motion commands are made by
this tool. The 3D renderer is idle while Real Playback is open; the move-list/video
workflow also initializes independently of WebGL availability.

Validation: pure-data regressions cover time units, ordering, missing data,
import/export, invalid marks, video identity and differing simulator snapshots.
Browser smoke testing uses a labeled synthetic test clip, not real robot evidence.

## What is actually reused

`runner.py` extracts source functions into a generated translation unit and
compiles them with `host/runtime.cpp` and the repo's **unmodified**:

- `moveToPoint.cpp`, `moveToPose.cpp`, `turnToHeading.cpp`, `turnToPoint.cpp`,
  `swingToHeading.cpp`;
- PID, exit condition, pose, timer, angle/curvature math;
- `robot/motion_config.hpp`, drivetrain geometry and cascade configuration;
- pure `cascade_home::Controller` from `cascade/return_home.hpp`.

The facade defaults to this fork's synchronous script motion semantics even when
a call omits `async=false`. A route can opt into `motiontest::asyncMotions(true)`:
lift/claw commands and delays then run during driving, while the next chassis
motion waits for the previous one. `waitUntil(distance)` and `waitUntilDone()`
use the actual controller's progress/completion, including early exits/timeouts.
The host-only cooperative worker runs the unchanged controllers and yields at
their delays; virtual time, not operating-system timing, schedules execution.
The last outstanding motion finishes before the run ends. This does **not**
emulate the whole PROS scheduler or validate real hardware cancellation.
Motion control updates every 10 ms; host kinematics record on a 5 ms grid, also
including shorter intervals when an exact route delay falls between grid ticks.
The host adapter supports the route's one-shot `chainNextMotion()` markers:
Point/Turn early exits retain output for the next controller, with the shared
50 ms handoff deadline; unmarked endpoints and failed exits command zero.
Cascade requests
continue during drive motions and waits. The latest valid height request replaces
a pending/running lift target with its own timeout and voltage options; invalid
requests retain the accepted target. Request-specific voltage bounds,
first crossing/tolerance stops and timeouts are retained for archived height
moves. The separate nonblocking `returnToBottom()` runs the firmware's shared
switch-return controller. It drives down at 11 V, then seats at 8 V for 200 ms
after a simulated limit switch closes at the calibrated bottom. It does not
command the claw. This is an ideal switch and hard stop, not a model of switch
bounce, string behavior, or impact. Archived preview fixtures can call
`returnToBottom8V(5000)` to cap that descent at 8 V; this does not add an
8 V function to the current firmware.
`lowerToHeight()` uses the firmware's
downward-only PID and never raises the lift; like other host lift moves, it
uses ideal height feedback and the approximate powered response.

Solo AWP's optical gate uses the real color classifier and sample-confirmation
rule against synthetic readings. In **Robot configuration → Run setup →
Simulated optical toggle**, select **Assume color match** (the synthetic target
appears after 240 ms), **No match · timeout**, or **Sensor unavailable**.
Timeout and gate-required behavior come from the saved route constants. The
gate does not read hardware, derive color from CAD, or validate field contact.

The host odometry and physical poses start equal and integrate ideal measured
travel. A scripted mid-run `chassis.setPose()` resets **only the controller's
odometry**; it never teleports physical ground truth. Playback shows both when
they differ. There is **no EKF, sensor noise, wall-distance reset or drift model**.
`wallReset()` produces an explicit source-line
error and leaves a partial playback; it is never a fake successful reset. Diagnostic
hardware functions without adapters fail to compile. They are not silently run.

## Model, assumptions, and known limits

### Closed-loop fixed-field collisions

Interactive launches use **Fixed field**. Choose **Robot Configuration →
Robot collisions → Off** for an unconstrained comparison. Headless/API
defaults and recordings without collision metadata retain Off. For a
headless fitted run pass a settings file containing
`{"robotCollisions":"fixed","fitStart":true}`.
Restart an older server, then **Simulate** to generate contact-aware frames.

The C++ host still executes the real, unchanged LemLib algorithms at 10 ms. Their
commands feed the existing first-order drivetrain response. A persistent Node
process runs Rapier and exchanges step requests/replies on dedicated pipes
(child fd 3/4); stdout carries telemetry separately. C++ waits for the resolved
pose before updating ideal odometry and running the next controller update.
Physics advances at most 5 ms at a time, with smaller substeps limiting maximum
shape-surface travel to 0.1 inch, including rotational travel. CCD is also enabled.
COM velocity is compensated so free-space movement applies at the odometry
origin, not the geometry-derived center of mass. `setPose()` changes only the
estimate after startup. It cannot move the physical body through an obstacle.

`robot-geometry.mjs` constructs the same **302 separate shapes** for the response
backend and browser preview (24 drivetrain, 278 aligner). The concave aligner's
openings stay empty. One dynamic body locks Z, pitch and roll; it can translate
and rotate horizontally. Only walls, goals and matchloader structures block it.
Field toggle bars remain visible and nonblocking. In fixed mode, the object
world replays the resolved chassis as a kinematic body with the same CAD
proxies. It pushes loose pins and cups; they do not push back on the robot.
This one-way response does not simulate a jam or a change in traction.

Robot contacts use zero restitution and friction 0.55. Geometry-derived mass and
inertia are uncalibrated assumptions, not measurements of the complete robot.
The 0.01-inch contact skin, 12 solver iterations and contact natural frequency
1000 are **numerical solver choices**, not measured impact/compliance parameters.
The stiffer contact avoids the engine's default soft contact yielding to repeated
velocity commands. The response does not model traction, tipping, climbing,
upper-mechanism impacts, suspension, wheel slip or real impact forces.

After any configured wall fit, starting penetration over 0.005 inch fails explicitly with the part and obstacle
IDs. No hidden repositioning is performed. A physics failure, malformed/nonfinite
reply, missing process or five-second response timeout ends the run with an error;
there is no collision-free fallback. Penetration exceeding 0.1 inch is also an
explicit simulation fault. Ordinary blocked moves keep their original timeout
and controller exit logic: contact is not automatic success or a reroute.

Exports retain per-frame contacts, actual velocities, maximum penetration and
contact start/end events with simulation time, source line and both object IDs.
Frames highlight any blocking contact during their preceding physics interval;
events preserve the finer substep time. An active contact when recording ends is
`CONTACT_AT_END`, not a falsely reported separation. Red is recorded blocking
contact; orange is an ignored toggle/piece overlap. With Off, red reverts to the
legacy query-only preview. A `CONTACT_TIMEOUT` warning states correlation, not
proof that contact was the timeout's sole cause.

The collision module, registration JSON, field geometry, engine lockfile and
configuration are hashed/recorded with runs; a rebuild rereads them. Real robot
code, PID settings, routes and mechanism logic are not changed by this mode.

Run the repeatable evidence suite (writes only ignored `runs/collision-validation/`):

```sh
python3 tools/auton_sim/validate_collisions.py
```

It freezes a source snapshot, runs Pure Pursuit Benchmark, Prog Skills and Four
Pin with response Off/Fixed, then a 60-second blocked-motion stress case. Inspect
`summary.json` and individual playback files; timeouts are reported, not hidden.

### Guided matchloader stop

In **collision Off only**, Skills defaults to an optional, **assumed guided stop** at robot-center route
coordinates `(58.8, -11.3)` supplied by the operator. This is field `(58.8, -59.3)`
with the current -48-inch display offset. Enable/disable or edit it under Robot
Configuration. It does not change robot firmware, route targets, PID gains or
the matchloader's independently dimensioned visible geometry.

The center must cross the stop from higher Y, within ±1 inch of dock X, with
the nose within ±15° of +Y. Those capture limits and ideal lateral centering are
provisional assumptions, not measured CAD clearance. Contact centers X and blocks
further reverse translation at dock Y; it preserves heading. Ideal tracking pods
measure the constrained travel (not spinning motors). Moving forward releases it.
Contact never automatically resets odometry. The route's existing `setPose()`
performs that correction. A reset made before contact emits a warning and does
not teleport the physical robot. This remains true for resets away from the dock.
The event list and **Inspect → Drive & scoring** distinguish contact from a position reset.
Fixed-field response forcibly disables this fixture; real modeled geometric
contact replaces artificial centering. Bumper compliance, wheel slip and measured
docking forces remain unmodeled. Changing field rotation does not rotate these route-frame coordinates.

On a branch that provides the P10 docking controller, Auton Studio can run it
with a synthetic range to an ideal plane, including X/Y steering and a range-only
stop. The restored Prog Skills uses coordinate-based moves instead.
The reported millimeters are simulated, not calibration. With assisted
interactions on, a latched claw intake is evaluated over the dock approach and
pickup wait, not just at the motor-command frame. A piece is only collected if
the grip reaches the modeled loader before departure. A range exit outside
claw reach is shown separately. The simulated current signal still uses an
assumed 160 ms delay; replaying a missed pickup does not feed back into the
already-completed route. Quick Preview shows the motion, not pickups or scoring.

### Robot and lift

- The chassis comes from **Chassis Copy 1.step** with CAD colors and placements
  imported by Open Cascade XDE. Playback hides embedded reference pieces, the
  old `Roller - Main` and superseded parts without editing the STEP or GLB.
  The newer Brain, tank, motor housings, lift, hinged jaws and front toggle
  linkage are approximations based on the team's photos and videos, scaled
  against the frame and half-inch hole spacing. Wiring is omitted.
- The six drive wheels and their coaxial gears turn from resolved left/right
  travel, not motor commands. A blocked chassis does not spin its wheels in
  playback. The telescoping stages move by ⅓, ⅔ and all of the recorded lift
  extension relative to the fixed mast. These proportions approximate the rigging.
- The claw opens through **26° per jaw**. The front 1×1 angles stay fixed from the
  drivetrain to the shaft bearings. Only the bent shafts and their tie bar
  pivot (estimated 72° raised to 5° above level deployed). The cylinder rod
  follows the tie bar. The motor stack is placed about 0.2 in above the
  middle tire from the side photo, not a surveyed CAD dimension. The **145 ms jaw** and **230 ms
  toggle** strokes are visual assumptions, not measured delays. Scrubbing
  reconstructs each stroke on the recorded clock, including a reversal midway.
  These animations do not delay commands or change when simulated pieces attach
  or release.
- The user confirmed the odometry origin is **1 inch away from the aligner from
  the CAD origin**, with no sideways offset. The screenshot-identified aligner
  is at negative CAD X, so the origin is CAD `(1, 0)` inches. CAD +X/intake is
  treated as robot forward, CAD +Z is up, and robot right is CAD -Y. Floor is the
  lowest of the six drive-wheel bounds, not the total assembly bounding box.
  This is a registration convention, not an independently surveyed calibration.
- **Telemetry → Collisions → Wireframe** shows separate chassis/motor boxes and
  wheel envelopes in cyan and the aligner's occupied plate geometry in orange.
  The two concave aligner plates are tessellated and partitioned into convex
  prisms of their actual CAD thickness. Holes and the center opening remain
  empty. No full-robot convex hull is used. Only the **302 drivetrain and
  aligner shapes** affect the recorded fixed-field response.
- In 3D, Wireframe also shows approximate moving envelopes for the rails,
  carriage, guard, claw and toggle arms. An **amber fill on a moving part** is
  a nonblocking overlap preview for the current frame, not a recorded impact.
  The outline by itself just shows the shape being tested. Scrub the approach
  to check how the gaps change. **Scan mechanism overlaps** checks all recorded
  frames (even ones skipped at high playback speeds) in a separate query world.
  Select a result to jump to the start of that mechanism/object overlap. The
  scan excludes held pieces and the floor; a pin or toggle touch may be
  intentional. The preview cannot catch every contact between
  frames, simulate bending or validate the actual jaw reach and toggle sweep.
- In **collision Off**, current intersections turn the affected proxy regions **red**, even with the
  wireframe hidden. They are queried in a separate, unstepped Rapier world with
  one robot rigid body and multiple sensor colliders. Field geometry and replayed
  object poses are shared with the existing simulator. Floor contact and objects
  currently carried by the claw are excluded. Contact sets are discarded on
  each frame: no collision history for Off-mode recordings. Fixed-field mode
  instead displays recorded blocking contacts as described above. The video recorder naturally
  records whatever is visible, including red highlights.
- These queries never alter robot trajectories, odometry, PID behavior, object
  physics, or the guided docking assumption. Scrubbing recomputes the current
  intersections. A clear frame is **not** a whole-robot clearance certification:
  the field is a dimension-based reconstruction, and the collision coverage is
  intentionally drivetrain/aligner-focused.
- Nose heading: zero along +Y, clockwise positive. Route XY is unchanged in C++.
  A configurable Y translation is applied **once** when placing it on the field
  (default −48 inches for current Elims/AWP/Skills). Center-frame test functions
  such as `forward48` should use **0** instead.
- Tank wheel speed comes from 2.75-inch / 450-RPM nominal wheel geometry and
  10.75-inch track width. Speed is proportional to the real controller outputs.
  An **assumed 80 ms motor-response time** smooths the otherwise instantaneous
  change in velocity. This is a first-order response, not measured acceleration,
  friction, slip, load or braking. Set to 0 to inspect the instantaneous model.
- The host feeds simulated carriage height into the autonomous height controller.
  Its [December motion fit](../../docs/cascade-motion-model.md) uses the IMG_1988
  ruler scale and P6 logs, checked against IMG_1989. Full-power steady speeds
  are **47.3 in/s up and 75.9 in/s down**; the speed approaches its target with
  time constants of 108 and 40 ms, respectively. A 29-inch move at 12 V takes
  roughly 0.72 s up or 0.42 s down, not counting route waits.
  The 6/8 V anchors are 18.9/32.9 in/s up and 45.0/60.1 down. Changing a
  12 V rate scales that direction's curve. Speeds between anchors are
  interpolated; below 6 V, including the 1.8 V lower command, the line to zero
  is an extrapolation. Zero voltage holds instantly. This approximation omits
  load, backlash, end-stop rebound and brake travel.
- Height means **top of moving carriage**, not claw pivot or pin tip. Playback
  reads `config.bottomHeightIn` from each run (**6 inches** in the current
  configuration), so old runs retain their own reference. The simulator
  does not resimulate the rotation encoder/string estimator: feedback is ideal
  height. Below-bottom debug estimates are kept in the graph, but the displayed
  physical carriage marker stops at the bottom. String payout is not modeled.
- The grip is 9 inches behind the odometry center. Its estimated vertical offset
  from the carriage top is **−2.75 inches**. At the 6-inch carriage minimum the
  jaws center at **3.25 inches** above the floor. This changes the grip, not the
  lift calibration. Use Robot Configuration to enter a measured offset.
- The host starts with the claw closed and an optional preload, then commands
  toggle deployment at autonomous entry. Verify actual linkage travel, release
  timing and clearances on the physical robot before relying on the route.

### Rebuild the CAD assets

The STEP file is not copied into the repository. The generated GLB and collision
JSON live in `web/assets/`; metadata records the source SHA-256 and units.
The optional converter environment stays ignored and outside robot firmware.

```sh
python3.11 -m venv tools/auton_sim/.cad-venv
tools/auton_sim/.cad-venv/bin/pip install -r tools/auton_sim/cad/requirements.txt
tools/auton_sim/.cad-venv/bin/python tools/auton_sim/cad/convert_step.py \
  '/Users/enoch/Downloads/Chassis Copy 1.step' tools/auton_sim/web/assets/robot.glb
node tools/auton_sim/cad/prepare_robot.mjs
```

The original STEP declares meters; OCCT imports into millimeters, exports GLB
in meters/Y-up, and the renderer converts to inches/Z-up before applying the
confirmed XY origin. `prepare_robot.mjs` checks the six wheels and two identified
aligner halves, then creates the independent collision model. The detailed GLB
is about 60 MB; initial page load can take longer than subsequent route rebuilds.
No STL or color-stripping conversion is involved.

Regression tests cover the unit/axis registration, six-wheel floor, aligner area
and thickness preservation, convexity, open cutout, chassis gaps, clockwise
heading/route shift, retained single rigid-body ownership, held-object exclusion,
contact clearing, and no modification to input frame/telemetry data. Visual QA
checks the imported assembly and red overlap/wireframe against the screenshot.
The simulation is not a physical collision/clearance validation.

### Game objects

**2026-11-03 field update:** drawing-based rounded-square goals, ribbed open cups
and pins, framed loaders, four static toggle bars and perimeter
rails replace the previous primitive rendering. Select metal (140.50-inch inside)
or portable (140.40-inch inside) perimeter. CAD download was located but blocked;
these are reconstructions from VEX Appendix A, not imported STEP meshes.
Nominal gray 24-inch tiles are trimmed to the perimeter. The visual tape layer follows the midfield, autonomous and load-zone pattern in `references/TapeLineSpecs.png` and rotates with the field. It is not a physics obstacle.

The Skills field defaults to **90° counterclockwise**; Match and Sandbox default
to **0°**, leaving the C++ route untouched. **Rotate field 90°** beside Routine
switches between 90° and 0°; press **Simulate** to apply it to playback
and physics together. Selecting a known Skills/match routine selects its field
and orientation default; diagnostic/custom routines preserve the selected field.
Changing the Field dropdown also restores that field's orientation default.
The advanced rotation dropdown remains available for 180°/270° (shown as a mixed
checkbox state); discarding edits restores the loaded run's orientation.
At 90°, both goals beside the Skills approach are red alliance goals. Goals retain
their drawing IDs: the first is R-W, the second R-S. The optional four-pin
rehearsal stack follows R-W. Field rotation applies to physics and all fixtures/objects,
not just the camera. Either rotation control can restore the original 0° drawing.

Rapier runs gravity/contact in SI units (9.81 m/s²) with 5 ms steps and CCD for
moving objects. UI/recorded coordinates are inches. Cups/goals use convex shell
segments so their bores remain open. Pin shapes use tapered segments/flanges.
Detailed ribs, flex, pin color end geometry, goal pockets and exact nesting are
not reproduced. Masses (pin 90 g, cup 60 g), friction .55, restitution .05 and
contact thickness are **assumptions**, not collected sensor/material models.

**Assisted pickup is the default** (`nearest-combo`). Each standing cone is
already a cup with a pin above it. At a wall, only the middle assembly is a
combo. The empty side cups and the horizontal pins around each cross remain
separate. Closing the claw does not manufacture a pair from nearby loose pieces.

For a field pickup, the grip must be within the horizontal capture radius of
the lower piece's edge and within the vertical half-window of its center.
The default 2-inch radius plus a 1.58-inch rim allows 3.58 inches between
centers. The vertical limit is ±2 inches. An out-of-reach close leaves the
claw empty; it cannot pull a distant combo across the field. If an empty
side cup is closer than the center pair, the claw cannot reach through it.
Select **Issues → EMPTY_GRAB** to jump to a missed pickup.

**Matchloads:** The first successful pickup takes one pin. Each subsequent
load has a cup on the bottom and a pin above it. The claw takes the staged
pieces themselves. Their IDs follow them from the loader through carry and
release, so the same load cannot remain on display in the chute. A miss or a
second close while already holding something does not advance the feed.
The loader uses its chute center for the horizontal check (2 inches by
default), not the edge of an adjacent field piece. The next load appears
only after the grip clears the previous loader. Staging represents human
loading, not measured human timing or a rules check.

Opening within the configurable **6-inch goal zone** places the held assembly
on the nearest goal, adds an illustrative placement event/count, and leaves it
there for later stacking. Already-placed pieces are excluded from later grasps.
Opening away from every goal drops the pieces and restores dynamic contact/gravity.
The displayed nested pin/cup spacing and stack increment are stand-ins, not
reconstructed rigging or validated nesting. These assisted placements are **not
official points, collision/clearance tests, or proof of physical scoring**.

**Skills starts with empty alliance goals.** Match retains its custom rehearsal
stack of four pins on R-W. Switching field presets restores the preset default;
set a custom count afterward if needed. Pre-scored pins are protected from pickup
and are not new placement events. The robot's own startup preload is separate
and defaults to **None**.

Assisted placement uses the pieces the claw actually held. **Matchloads keep
their pickup order on every goal**: one pin for the first, then cup below pin.
For field combos only, the configured first goal (R-W by default) displays the
cup below the pin; other goals display the pin below the cup. Bottom pins seat
their modeled lower-flange chamfer on the goal rim, with the end inside the
depression, rather than resting the tip on top. Pin-to-pin pitch and combo
nesting remain illustrative. Existing scored scenario pieces are fixed fixtures
in both interaction modes, not a demonstration of free-stack contact stability.

**Robot Configuration → Placement & grasp** exposes the first goal and starting
pin count. Cups render at **55% opacity** so covered pins remain visible; select
a goal to inspect the recorded pin/cup counts. These are object counts, not
competition points. The first-goal override is ignored if that goal does not
exist in the chosen sandbox field.

Choose **Robot Configuration → Placement & grasp → Contact physics / reach
window** to retain the original force-limited model. In that mode,
closing selects the nearest object center inside the capture region. Multiple
candidates/empty grasps are flagged. A force-limited grip pulls a **dynamic** body
toward the moving grip; it is not teleported through obstacles. Contact can cause
lag (warned above 3 inches). Opening removes the grip force and retains velocity.
In contact mode, other objects can be carried only through contact, not arbitrary multi-object
attachment. This is provisional grasp physics, not a guarantee of nesting,
clearance, grip strength or scoring. Rapier has finite numerical tolerances, not
a mathematical guarantee of zero penetration under every condition.

Field geometry and each starting object's provenance are described in
[`FIELD.md`](FIELD.md). The viewport inspector and exported inventory include
initial coordinates, IDs and evidence labels. Missing detail remains a stand-in.
Skills removes neutral-goal preload pins. The staged matchload sequence is
specific to assisted mode, separate from the robot's optional startup preload.

## Launch from VS Code

Open the team workspace or the robot project folder. Press **⌘⇧P → Tasks: Run Task**:

- **8275K: Driver Simulator** opens practice. Choose **Auton** in the header
  to switch to autonomous simulation in the same tab.
- **8275K: Auton Simulator** goes straight to autonomous simulation. No USB
  controller, Brain, PROS upload or firmware build is needed.

Both share a localhost server (normally port 8767). Leave the first task
running; either task can reopen Chrome. After a Python backend update, run the
task again. It only reuses a server for the current backend and source file.
If an older one still owns the preferred port, the launcher opens the updated
server on the next available port without stopping the old task.

On a new session, choose a routine and field, then **Simulate**. Only the
chosen route is built. Press **▶** or Space to play. After a run, use the
same controls in the top bar to rerun or switch routines. Switching to
**Driver** pauses playback; **Auton** returns to it. A failed build leaves
the picker available. Save changes to `src/autons.cpp` before simulating.
**Code changed** means the visible replay predates the saved file. Hover over
the source badge to check the exact path and saved/playback revisions. Reload
the page to refresh the list after adding or renaming a function.

Use **Quick Preview** to check new waypoints, turns, waits and mechanism commands
without waiting for contact physics. The robot path is unconstrained and the
field pieces stay still; there is no matchloading or scoring in this mode.
**Simulate** runs the chosen physics settings without switching them to preview
settings. Full Skills physics can take tens of seconds; the loading screen shows
the current stage and elapsed time. Repeating a successful build with identical
source, model and settings reuses the previous result.
The route can call `superstructure.claw().intake()`, `.outtake()` and
`.stop()`. Playback treats intake/outtake as grasp/release commands; it does
not simulate ratchet backlash, motor current, or the hold-voltage transition.
For the Prog Skills matchloader wait, the simulator labels its current
confirmation as assumed after 160 ms of commanded intake. This rehearses route
timing; it is not evidence that the current spike or actual pickup occurred.

## Driver practice

**Keep the paired Brain powered off.** The simulator doesn't disable a controller's
radio link to a real robot.

1. Plug the V5 controller directly into the laptop with a USB data cable.
2. In VS Code, press **⌘⇧P → Tasks: Run Task → 8275K: Driver Simulator**.
   This checks the USB inventory, opens Chrome at `http://127.0.0.1:8767/#driver`
   and leaves the local server running. Repeating the task reuses that server.
3. Focus Chrome, then tap and release a controller button. Follow the seven
   prompts, returning to neutral between inputs. The mapping is saved locally
   for this browser, address and controller type. To change it, select
   **V5 connected → Remap**. If automatic detection misses a device, select
   **V5 controller → Map controls** once Chrome sees it.

The USB check is advisory. Only **V5 connected** confirms that Chrome can read
the controller. Without one, use the keyboard. Disconnecting, switching inputs,
losing focus or pressing Space stops simulated motion and clears the latches.
Center both sticks and release buttons before resuming.

| V5 input | Simulation |
|---|---|
| Left stick Y / right stick X | Drive / steer using the robot's deadband and LemLib curves. |
| L1 / L2 | Raise / lower; at bottom L2 runs only P20. |
| B | Home at 11 V, then seat at 8 V for 200 ms at the modeled switch. |
| R1 | Toggle the closing command on/off. |
| R2 | Hold to open, cancelling R1. Release to hold the current opening. |

The browser uses the [Gamepad API](https://developer.mozilla.org/en-US/docs/Web/API/Gamepad_API/Using_the_Gamepad_API).
The host compiles `host/driver_profile.cpp` against the robot's
`include/robot/driver_controls.hpp`, cascade settings and LemLib drive curve.
It exports button transitions and signed stick response tables once per source
revision. Reload after a code change. Inputs stay in the tab; no network request
is needed per frame. The practice model estimates physics separately.

Select **Driver** next to Record or append `/#driver` to the local server address.
This pauses the route and puts a separate robot
on an empty floor. The faint grid is spaced 12 inches apart; the mint chevron
marks the nose, opposite the claw. Drag to orbit or scroll to zoom. Side follows
the chassis, and Top stays oriented to the ground.

| Input | Simulation |
|---|---|
| W / S, A / D | Forward / reverse and steer left / right. Hold Shift for slower drive. |
| ↑ / ↓ | L1 / L2 lift. Lowering at bottom runs only the half motor (P20). |
| B | Home to the modeled bottom switch; either lift key takes over. |
| C / O | Tap to close / open the claw. The jaws stay in position until the next command. |
| T | Preview front shaft deployment or retraction, independent of the optical sensor. |
| Space / R | Stop simulated outputs at the current pose / reset robot and view. |

Steering builds over 160 ms. While driving, the center follows an arc of at
least 18 inches in radius, with a 120°/s turn-rate cap. At nominal full speed
that gives a roughly 26-inch radius. A / D alone lets the robot coast down
before pivoting in place at up to 180°/s. These are practice estimates, not
measured limits, and don't affect autonomous motion or firmware.

The keys on screen also accept mouse and touch input. Leaving Driver or losing
focus stops motion, including a jaw stroke or homing. The route, timeline and
recording remain separate. No X/autonomous shortcut, field interactions, color
targets or robot connection are active in Driver. The 39.5-inch upper travel
is a visual bound from the ruler footage, not a robot limit. Jaw motion and
toggle travel are illustrative. Browsers without 3D use a top view.

## Playback

- Open **Graphs**, **Video** (label a real run), **Record** (capture the 3D
  simulation), or **Robot configuration** (gear) directly from the header.
  Use **Auton** to return without rebuilding the run.
- On the field, press **I** to show or hide the inspector. From **Telemetry**,
  open **Commands** (including expandable C++ source), **Collisions**, **Issues**
  or **Inspect**. The back arrow returns to Telemetry; **Hide inspector**
  frees up the field. **Esc** closes an open menu first, then returns from a tool
  to the field, backs out of a detail or hides the inspector, one step per press.
- Scrub the timeline, select 0.25×–4× speed or jump between commands. Open
  **Step and jump** (…) beside the speed selector for **Back to start**,
  **Previous frame**, **Next frame** and **Next release**. Outside interactive
  controls, **Space** plays or pauses and **← / →** step one recorded frame.
- Click the speed trace or open **Graphs** for six plots: speed, turning rate, X/Y acceleration
  magnitude, carriage height/target, drive commands and lift speed. Click to seek.
- **Robot configuration** shows read-only source geometry and editable field
  rotation, perimeter and simulation assumptions. **Discard edits** restores
  the loaded settings; **Apply & rebuild** validates them and reruns locally.
- Right drag: orbit; middle drag or Ctrl+right drag: pan; wheel: zoom. These match
  Onshape's default mouse mapping, not every user's customized preset.
- **F** fits the field. **Top** and **3D** are field presets. **Robot** follows
  the chassis and moving carriage during 3D playback. Use **View options →
  Robot view → Front** for the Brain, tank and toggle linkage, or **Side profile**
  to compare the wheel clearance and fixed diagonal against a side photo. Click an object or
  use the selection dropdown; **Focus** preserves viewing direction. Select a goal
  and **Side** for a close side view. **View options → Isolate selection** hides
  distant objects without changing physics.
- Changing camera/playback never reruns physics. Every scrub reads recorded body
  transforms; reverse scrubbing does not try to reverse gravity.
- Lift graph: cyan estimate, gray target, orange current time. In 3D, turn on
  **View options → Grip & height guides** to see the floor-to-carriage ruler
  and orange grasp point. Its vertical offset can differ from the carriage top.
- **Issues** entries jump to the event. **Inspect** shows held objects
  and illustrative placements, not official competition points. The exported
  run retains all diagnostics.
- **Telemetry → Export → Playback JSON** saves frames, object transforms, source
  snapshot/hash, options, warnings and outcomes. **Field inventory** saves initial placements.
  The newest complete/partial simulation is also in ignored `runs/latest.json`.

### Download a video

1. Open **Record**. Set your camera angle with right-drag, zoom with the wheel,
   and adjust **View options → Field of view**. Switching from the field preserves
   camera position, orbit target and FOV; starting a recording does not fit/reset it.
2. Select playback speed, then **Record from start** or **Record from current time**.
   Playback starts automatically. Orbit/pan/zoom/FOV changes during playback are
   included in the video. Pause and timeline jumps are recorded too.
3. The recording finishes at route end, or use **Stop & prepare download**.
   Preview the result and click **Download video**. Download before refreshing
   or closing the tab; the browser holds the latest video in memory, not on the server.

No screen, webcam, microphone or robot permissions are needed.
The export is silent, 1280×720, up to 30 fps, normally WebM (VP9/VP8), with MP4
fallback where supported. It copies the actual rendered 3D canvas immediately
after rendering; it does not substitute another camera or reconstruct motion.
The full viewport is letterboxed, never cropped/stretched, so its camera view and
FOV are retained. HTML menus/HUD are not included. Rendering/encoding speed depends
on the computer; this is a real-time recording, not frame-perfect offline export.
Keep the browser visible. Hiding the browser or leaving **Record** stops capture
and labels the partial clip. Rebuild is disabled while recording/finalizing.

The maximum downloadable size is **strictly less than 20,000,000 bytes** (decimal
20 MB). Bitrate adapts to duration/playback speed, with reserve for encoding
overhead. A 17.5 MB streamed-data cutoff stops unexpectedly long recordings early;
the final blob is checked again before enabling and performing download. Browser
bitrate/timeslice values are hints, so a delayed oversized final chunk produces
an error rather than an oversized or binary-truncated video. Use a shorter clip
or faster playback to retry. No cloud upload or extra runtime dependency.

Browser API references: [canvas captureStream](https://developer.mozilla.org/en-US/docs/Web/API/HTMLCanvasElement/captureStream),
[MediaRecorder](https://developer.mozilla.org/en-US/docs/Web/API/MediaRecorder/start),
and [delayed dataavailable chunks](https://developer.mozilla.org/en-US/docs/Web/API/MediaRecorder/dataavailable_event).
The implementation is local, not copied sample code.

### Derived metrics

`web/metrics.mjs` analyzes recorded frames without feeding anything back into
control or physics. X/Y, angular and lift velocities use exactly a trailing
100 ms interval, interpolating its beginning when timestamps are irregular.
Speed is the magnitude of that X/Y velocity. Acceleration is the magnitude of
the change in smoothed X/Y velocity divided by actual elapsed seconds; turning
therefore contributes lateral acceleration. Heading is continuous, not wrapped.
Raw X/Y differences are retained separately in the analysis module.

First-window values are unavailable, not zero. Invalid channels, duplicate or
backward timestamps, or gaps over 20 ms reset the affected derivative window;
graphs leave gaps. Height and motor commands are unfiltered recorded values.
The graph cursor marks the same frame as the robot and object playback. These
are **simulated values under assumptions**, never physical sensor measurements.
Cached plot backgrounds keep rendering work out of the host motion loop (which
already finished before playback). No new robot dependency or telemetry task.

## Validation and extension

```sh
python3 -B -m unittest discover -s tools/auton_sim/tests -p 'test_*.py' -v
cd tools/auton_sim && npm test
```

Tests cover source extraction, loop/hook execution, latest lift request replacement, source
errors, actual-motion concurrency, finite frames, reproducibility, coordinate
conversion, gravity, contact and hollow goals/cups. See `VALIDATION.md` for the
actual checks performed. No firmware flashing, PID retuning, commits or pushes.

Future work: measured lift/drive response and grip offset; exact field clusters;
timed/finite human-feed scenarios; physical registration/clearance checks and broader
collision coverage if needed. The imported geometry and planar contact response
remain an uncalibrated approximation, not a compliance or impact-force model.

## Credits

- Team 8275K autonomous routes, configuration and customized motion sources remain
  authoritative. LemLib source comments/license credits remain untouched; see the
  repository license and existing LemLib credits. The host facade follows the
  existing `tests/motion_fakes` pattern rather than importing another framework.
- Three.js 0.180.0 (MIT), Rapier JS 0.17.3 (Apache-2.0); their licenses are shipped
  with the pinned npm packages. Dependencies are not incorporated into firmware.
  The response design follows Rapier's [dynamic-body and CCD documentation](https://rapier.rs/docs/user_guides/javascript/rigid_bodies/),
  checked against the installed 0.17.3 API. No engine upgrade was made.
- User-supplied Onshape STEP assembly and aligner-identification screenshot remain
  the robot geometry sources. Open Cascade's [XDE workflow](https://github.com/Open-Cascade-SAS/OCCT/wiki/xde)
  preserves assembly placements/colors through `cadquery-ocp` 8.0.1.1.0; this is an
  optional local conversion dependency only. [Rapier compound colliders](https://rapier.rs/docs/user_guides/javascript/colliders/)
  inform the separate convex-material representation; no whole-robot hull.
- Official VEX Robotics Override Appendix A drawings © VEX Robotics, linked and
  retained as measurement references; no claim of ownership or CAD redistribution.
- [MoSim](https://mosimulator.com/) is visual/workflow inspiration only; no MoSim
  code/assets reused. [Onshape navigation](https://cad.onshape.com/help/Content/View/view_navigation_and_the_view_cube.htm)
  supplies the default camera-control convention, not code.
- This simulator implementation is AI-assisted engineering tooling; students
  should review assumptions and author their own conclusions and notebook entries.
