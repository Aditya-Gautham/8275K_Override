# 8275K autonomous rehearsal simulator

Host-only 3D preview of the team's tank-drive autonomous code. It does not upload,
connect to a controller, alter calibration, or enter the PROS firmware build.
All files and generated outputs live under `tools/`.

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
There is no cloud service, CDN at runtime, USB transport, or live robot connection.
If the browser cannot create a WebGL context, Playback automatically uses a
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

Select Prog Skills and **Rebuild** after editing the route. Existing playback is
a saved run, not a live view of the source. Definitions and motion calls inside
helpers retain their original source-line links. No robot source edit is needed
to simulate this calling convention.

Collisions default to **Off** so the full route loads without a startup-overlap
abort. Enable **Robot Configuration → Robot collisions → Fixed field** and
rebuild when checking clearance. Fixed-field collisions apply to a nested routine's starting pose. With
the current `fourPinStack()` start `(7.8, -14.5, 215°)` and route Y offset `-48`,
the simulated chassis overlaps the south wall at startup. This is a geometry
fault, not an unsupported function call. The simulator does not silently move
the robot or fall back to collision Off when Fixed field is selected.
The default collision-off preview is not evidence of physical clearance. Confirm the starting pose,
route frame, and collision geometry before relying on collision-enabled runs.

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
It starts at (-53, -60.5, 90), turns toward the first forward path segment, then
calls `chassis.follow(asset, 6, 4000, true)`. The 6-inch lookahead is unchanged;
the timeout is a ceiling, not a requested duration. No mechanism actions are added.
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

Open **Real Playback** next to Playback. Choose an MP4/WebM (or another format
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
this tab. The 3D renderer is idle while Real Playback is open; the move-list/video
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
first crossing/tolerance stops and timeouts are retained. R1's driver-only home PID
is not substituted for the autonomous constant-voltage controller.

The host odometry and physical poses start equal and integrate ideal measured
travel. A scripted mid-run `chassis.setPose()` resets **only the controller's
odometry**; it never teleports physical ground truth. Playback shows both when
they differ. There is **no EKF, sensor noise, wall-distance reset or drift model**.
`wallReset()` produces an explicit source-line
error and leaves a partial playback; it is never a fake successful reset. Diagnostic
hardware functions without adapters fail to compile. They are not silently run.

## Model, assumptions, and known limits

### Closed-loop fixed-field collisions

**Robot Configuration → Robot collisions → Off** is the default for new
runs. Choose **Fixed field** to opt into contact-aware simulation. Recordings with
no collision-mode metadata remain Off; viewing them does not run new physics.
Restart an older server, then **Rebuild & simulate** to generate contact-aware frames.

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
Field toggle bars remain visible and nonblocking. Existing pin/cup interactions
run afterward on the resolved trajectory, unchanged: loose pieces do not push
the robot, and the robot is not a general loose-object pusher.

Robot contacts use zero restitution and friction 0.55. Geometry-derived mass and
inertia are uncalibrated assumptions, not measurements of the complete robot.
The 0.01-inch contact skin, 12 solver iterations and contact natural frequency
1000 are **numerical solver choices**, not measured impact/compliance parameters.
The stiffer contact avoids the engine's default soft contact yielding to repeated
velocity commands. This does not model traction, tipping, climbing, upper-mechanism
clearance, suspension, wheel slip or real impact forces.

Starting penetration over 0.005 inch fails explicitly with the part and obstacle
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
Events and the Overview panel distinguish contact from a mere position reset.
Fixed-field response forcibly disables this fixture; real modeled geometric
contact replaces artificial centering. Bumper compliance, wheel slip and measured
docking forces remain unmodeled. Changing field rotation does not rotate these route-frame coordinates.

### Robot and lift

- Colored robot mesh imported from the supplied **Chassis Copy 1.step**, with
  assembly placements and CAD colors preserved by Open Cascade XDE. Reference
  pins/cups embedded in the CAD are excluded from the attached robot. The whole
  assembly is rigid for display; the cascade and toggles do not articulate.
  The long `Roller - Main` toggle bar is also hidden at the user's request;
  original STEP/GLB assets, drivetrain/aligner colliders, and field toggles remain
  unchanged. Rebuilding the metadata excludes this bar from visible bounds.
- The user confirmed the odometry origin is **1 inch away from the aligner from
  the CAD origin**, with no sideways offset. The screenshot-identified aligner
  is at negative CAD X, so the origin is CAD `(1, 0)` inches. CAD +X/intake is
  treated as robot forward, CAD +Z is up, and robot right is CAD -Y. Floor is the
  lowest of the six drive-wheel bounds, not the total assembly bounding box.
  This is a registration convention, not an independently surveyed calibration.
- **Collision wireframe** in Overview shows separate chassis/motor boxes and
  wheel envelopes in cyan and the aligner's occupied plate geometry in orange.
  The two concave aligner plates are tessellated and partitioned into convex
  prisms of their actual CAD thickness. Holes and the center opening remain
  empty. No full-robot convex hull is used. The upper structure and mechanisms
  are visual only; channel holes, tire rollers and compliance are not represented
  by the simpler drivetrain collision shapes.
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
- Lift height is an ideal, finite-rate actuator fed into the real autonomous
  height controller. Default full-voltage rise/lower rates are **assumed 24 in/s**.
  The downward base command is 1.8 V, so this assumption gives 3.6 in/s lowering.
  Do not use it as a measurement of the actual cascade.
- Height means **top of moving carriage**, not claw pivot or pin tip. Current
  config bottom is 3.8 inches; no old 6-/14.25-inch value was imported. This v1
  does not resimulate the rotation encoder/string estimator: feedback is ideal
  height. Below-bottom debug estimates are kept in the graph, but the displayed
  physical carriage marker stops at the bottom. String payout is not modeled.
- Rear grasp point is 9 inches behind center. Grip Z offset from carriage top is
  **unknown**: default 0 is a clearly labeled stand-in. Enter a measured offset
  in Robot Configuration before relying on reach/release warnings. Capture region is
  provisionally ±2 inches vertically and 2 inches horizontally about object center.
- Startup claw closed, optional preload; shared autonomous entry deploys toggles.
  Both are logical commands, not verified piston travel. No piston-delay model.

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
The floor uses plain gray 24-inch tiles (outer edges trimmed to the perimeter),
without floor textures or tape overlays.

The Skills field defaults to **90° counterclockwise**; Match and Sandbox default
to **0°**, leaving the C++ route untouched. **Rotate field 90°** beside Routine
switches between 90° and 0°; press **Rebuild & simulate** to apply it to playback
and physics together. Selecting a known Skills/match routine selects its field
and orientation default; diagnostic/custom routines preserve the selected field.
Changing the Field dropdown also restores that field's orientation default.
The advanced rotation dropdown remains available for 180°/270° (shown as a mixed
checkbox state); discarding edits restores the loaded run's orientation.
At 90°, both goals beside the Skills approach are red alliance goals. Goals retain
their drawing IDs: the first is R-W, the second R-S. The custom four-pin starting
stack follows R-W. Field rotation applies to physics and all fixtures/objects,
not just the camera. Either rotation control can restore the original 0° drawing.

Rapier runs gravity/contact in SI units (9.81 m/s²) with 5 ms steps and CCD for
moving objects. UI/recorded coordinates are inches. Cups/goals use convex shell
segments so their bores remain open. Pin shapes use tapered segments/flanges.
Detailed ribs, flex, pin color end geometry, goal pockets and exact nesting are
not reproduced. Masses (pin 90 g, cup 60 g), friction .55, restitution .05 and
contact thickness are **assumptions**, not collected sensor/material models.

**Assisted nearest-combo mode is the default.** Closing within the configured
horizontal grasp radius of a loader (default 2 inches from the rear grip) draws
a **fresh human-fed pin/cup pair**. Each loader retains a visible ready combo as
an unlimited, instantly replenished supply. Ready-stock illustrations are not
physics bodies or scoring inventory. Each pickup gets distinct IDs and can be
carried, dropped, or placed independently. No distant field pieces are consumed
to fake a loader pickup. Repeated close while holding does not spawn extras.

This models off-field human feeding by request, not measured operator timing,
vertical reach, stock limits, loader mechanics, or loading-rule compliance.
Outside the loader radius, closing still selects the nearest available pin/cup
pair in the field's marked clusters. Both attach to the rear grip and follow the
robot/cascade. If no complete pair remains, an existing single pin can be held
with a warning. Only the explicit loader supply model creates new pieces.
Pickup is deliberately nearest-object assistance, even beyond physical reach;
those cases carry an `ASSISTED_REACH` warning.

Supplied objects have `null` entries in earlier `objectStates` frames: they are
hidden and excluded from collision queries before their supply event. Backward
scrubbing does not show future pickups. The ready combo stays in the loader.
Contact-physics mode keeps its existing reach checks and no assisted supply.
Supplied identities and carried/placed poses are repeatable; freely colliding
field objects can show small solver variations after runtime body insertion.

Opening within the configurable **6-inch goal zone** places the held assembly
on the nearest goal, adds an illustrative placement event/count, and leaves it
there for later stacking. Already-placed pieces are excluded from later grasps.
Opening away from every goal drops the pieces and restores dynamic contact/gravity.
The displayed nested pin/cup spacing and stack increment are stand-ins, not
reconstructed rigging or validated nesting. These assisted placements are **not
official points, collision/clearance tests, or proof of physical scoring**.

The custom rehearsal setup now defaults to **four already-scored pins on R-W**,
the first goal in the current Prog Skills route. The top starting piece is a pin;
those four pieces are protected from pickup and are not counted as new placement
events. This deliberately overrides the normal first-goal starting inventory,
not the published competition/Skills rules. It is separate from the robot's
startup preload, which now defaults to **None** so the startup open call does not
add an unrequested fifth pin. Select Pin/Cup explicitly when the robot has one.

R-W receives **cup below pin**; R-S and other goals keep **pin below cup**.
The assisted placement arranges that order when the claw opens; it does not
invent a wrist actuation or change the autonomous source. Bottom pins now seat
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
Skills removes neutral-goal preload pins; automatic human match-loading is not
modeled. A missing match load produces an empty-grab warning.

## Playback

- Four workspaces separate the main tasks:
  - **Playback:** 3D field, essential robot/carriage/claw readouts, held assembly,
    illustrative goal-placement count, object inspector,
    Route & code timeline, and chronological warnings. General model assumptions
    are a separate disclosure within Warnings; the badge counts timed checks.
  - **Recording:** the same live camera/view, adjustable FOV, local video capture,
    preview and download. No screen, webcam, microphone or robot permissions.
  - **Advanced Metrics:** six synchronized plots for speed, turning rate, X/Y
    acceleration magnitude, carriage height/target, drive commands and lift speed.
    Click a plot to seek; the bottom playback controls work in every workspace.
  - **Robot Configuration:** read-only source geometry plus editable field rotation,
    nominal metal/portable perimeter and simulation
    assumptions. Unapplied edits are labeled; Discard restores the loaded run.
    Apply & rebuild validates ranges and regenerates the local playback.
- Right drag: orbit; middle drag or Ctrl+right drag: pan; wheel: zoom. These match
  Onshape's default mouse mapping, not every user's customized preset.
- F/Fit: field view. Top/3D: field presets. Select a goal and Side for a close side
  view; Isolate area hides remote objects, not changes physics. Focus selected
  preserves viewing direction. Click an object or use the selection dropdown.
- Play/pause, quarter-to-4× speed, timeline scrub, ± one recorded 5 ms frame,
  previous/next command and next release. Source highlights executable lines;
  expand C++ source at the top of Route & code. Left/right arrow keys move between
  focused tabs, or step frames when focus is outside interactive controls.
- Changing camera/playback never reruns physics. Every scrub reads recorded body
  transforms; reverse scrubbing does not try to reverse gravity.
- Lift graph: cyan estimate, gray target, orange current time. Ruler ends at
  carriage top; orange sphere is the grasp point, which may have a vertical offset.
- Warning buttons jump to the event. Assisted placements are shown separately
  from any competition points; no official automatic score is claimed.
- Robot Configuration and Rebuild rerun only this local host simulation. Switching
  tabs, seeking, and camera changes preserve the run and do not execute code again.
- Overview → Export this run → Playback JSON saves frames, object transforms, source snapshot/hash,
  options, warnings and outcomes. Export field inventory saves initial placements.
  The newest complete/partial simulation is also in ignored `runs/latest.json`.

### Download a video

1. Open **Recording**. Set your camera angle with right-drag, zoom with the wheel,
   and choose FOV with the labeled slider. Switching from Playback preserves
   camera position, orbit target and FOV; starting a recording does not fit/reset it.
2. Select playback speed, then **Record from start** or **Record from current time**.
   Playback starts automatically. Orbit/pan/zoom/FOV changes during playback are
   included in the video. Pause and timeline jumps are recorded too.
3. The recording finishes at route end, or use **Stop & prepare download**.
   Preview the result and click **Download video**. Download before refreshing
   or closing the tab; the browser holds the latest video in memory, not on the server.

The export is silent, 1280×720, up to 30 fps, normally WebM (VP9/VP8), with MP4
fallback where supported. It copies the actual rendered 3D canvas immediately
after rendering; it does not substitute another camera or reconstruct motion.
The full viewport is letterboxed, never cropped/stretched, so its camera view and
FOV are retained. HTML menus/HUD are not included. Rendering/encoding speed depends
on the computer; this is a real-time recording, not frame-perfect offline export.
Keep the browser visible. Hiding the browser or leaving Recording stops capture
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
