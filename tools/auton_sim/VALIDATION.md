# Implementation verification — 2026-10-31

This records software checks, not robot trials. No student reasoning, physical
measurements, scoring success or mechanical safety is asserted.

**Historical results:** The November 2 global nearest-pair snap and November 3
unlimited, instantly replenished loader are superseded. Current assisted pickup
checks local reach and consumes staged inventory: one pin first, then cup below
pin. The old pickup counts, placements and test totals below describe those
earlier versions, not validation of the current model. See [the field model](FIELD.md).

## Local pickups and staged matchloads — 2026-12-18

Rebuilt `progSkills` in the browser with fixed field collisions, Skills rotated
90° CCW, route Y offset −48 in, estimated grip offset −2.75 in and the default
2 in horizontal and vertical windows. Source SHA-256:
`79926b70c026d35f6eb91daa209c74b1375f237229c8e774753df43bfcd3bd75`.

- All 13,819 samples matched the earlier run for time, XY, heading, lift and
  claw command. Thirteen distinct piece IDs were present before capture and
  retained through seven assisted pickups. No program or route edits.
- At 2.380 s the grip was 6.53 in from the center wall cup. This registered
  as an empty close. The two interior pairs were captured at 6.450 and 11.140 s.
- The first matchload at 16.250 s was one pin. Each of the next four was a
  cup below a pin. Inspected the carrying pose at 6.700 and 23.000 s in Robot
  view. Counts are simulated events, not evidence of physical performance.

## Closed-loop robot contact response — 2026-11-11

This section supersedes the old **preview-only** collision limitations below when
`robotCollisions = fixed`. Off-mode retains the earlier behavior.

- **126 automated checks passed: 85 JavaScript and 41 Python.** Real C++ controller
  integration tests compare straight, reverse, turn, swing and pure-pursuit
  movement against Off: maximum position difference **0.000782 inch**, maximum
  heading difference **0.00582°**, 1,803 frames per run, identical exit reasons
  and motion completion timestamps. These are numerical comparisons, not robot
  accuracy measurements.
- Checked head-on and oblique high-speed wall impacts, sliding/corners, reverse
  release, raised-goal and matchloader contact, rapid rotation into a narrow
  obstacle using the thin aligner, and compound-geometry perimeter containment.
  Numerical penetration stayed below 0.1 inch. The original aligner opening,
  one-body ownership, registration and route offset tests pass. Floor, toggle
  and loose-object bodies are excluded from robot response.
- An unreachable wall target times out through the real controller; odometry
  follows constrained travel. A reset changes only the estimated frame, including
  its heading bias; the physical body remains in place. Invalid initial overlap
  fails with the offending part/obstacle. Repeated contact runs are deterministic.
- Protocol tests cover valid replies, wrong sequence, malformed data, nonfinite
  values, excessive penetration, closed pipes and a partial reply that never
  finishes. All failure cases explicitly fault; no collision-free fallback.
- **60-second autonomous wall-pressure stress + 2-second settling:** generated
  in **71.155 seconds**, including the full object pass. All 12,400 host steps
  and 48,341 adaptive physics substeps executed; normal motion exit was TIMEOUT
  at 60,000 ms. Maximum recorded penetration was 0.00000 inch with the configured
  contact skin. This is numerical separation, not proof of perfect real contact.
- Read-only localhost checks passed for API, HTML and both playback/module paths;
  JavaScript syntax and UI-contract tests passed. Interactive visual inspection
  was **not performed**: local browser use is disabled in this session's settings.

### Unmodified current-route evidence

Source snapshot SHA-256:
`ade933daee1dd228535de22fb0b37cb9604d7ae5cdf3cbb7521a0f2bf36f7a41`.
The validation tool verified that source did not change during this comparison.
Line references below belong to that snapshot, not future edits.

| Route | Off timeouts | Fixed-field timeouts | Newly exposed finding |
|---|---:|---:|---|
| Pure Pursuit Benchmark | 1 | 1 | Lower-wall contact during startup turn and later point moves; CENTER contact also appears in the recording. The existing final point timeout remains. |
| Prog Skills | 19 | 18 | Contacts with R-W, R-S, CENTER and the +X/−Y walls. New timeouts at lines 779 and 788 coincide with wall contact. Some other exits change, so total timeouts do not simply increase. |
| Four Pin | 2 | Not started | Starting pose overlaps `wall-Y--1` through `chassis-0:1:1:112:2`. Rejected without relocation or route edits. |

Prog Skills Fixed generated in 43.816 seconds for 50.14 seconds of playback;
Pure Pursuit Fixed in 8.648 seconds for 7.87 seconds. All three were run through
the existing object pass as well as the actual motion controllers. Fifteen of
Prog Skills' 18 timeouts coincide with modeled contact; this does not establish
contact as their sole cause. The fixture-driven Off comparison is an intentional
comparison mode, not evidence that fixed-field docking reproduces its artificial
centering behavior.

Detailed runs and summaries are generated under ignored
`tools/auton_sim/runs/collision-validation/`; regenerate with
`python3 tools/auton_sim/validate_collisions.py`. Each result records source/build/
collision hashes and settings. Numerical solver stiffness was increased after
high-speed tests demonstrated excessive penetration with Rapier's default soft
contact. No paths or PID gains were changed to obtain passing tests.

No firmware sources, route selection, PID settings or mechanism behavior were
edited as part of this collision implementation. Existing unrelated work was
preserved. No flashing, commit or push was performed. Whole-robot clearance,
upper mechanisms, traction, climbing, tipping, impact forces and loose-object
pushing remain outside the model.

## Unlimited human-fed loader supply — 2026-11-03

- In assisted-combo mode, closing within the horizontal grasp radius of a loader
  supplies a new, uniquely identified pin/cup pair from off field. Each loader's
  display-only ready pair stays visible, representing immediate human refill.
  No field pieces are consumed for these pickups. Holding/repeated CLOSE calls
  cannot spawn extra pairs; away-from-loader pickups and warnings remain intact.
- Nullable object-state entries hide not-yet-supplied pieces during replay and
  backward scrubbing. Collision queries explicitly exclude them without requiring
  a physics step. The static ready-stock illustration is not collision inventory.
- **75 tests pass:** 55 JavaScript and 20 Python. New tests cover repeated supply,
  distinct identities, preserved field inventory, rotated loader locations,
  pickup radius, future-object hiding/contact exclusion, repeated held CLOSE,
  contact-mode separation, and unchanged source trajectory coordinates.
- Rebuilt current Prog Skills source `9cd20ab1`: six supplied combos, six
  illustrative placements, 36 motions, 35.130 seconds. No `EMPTY_GRAB`,
  `SINGLE_PIN`, `ASSISTED_REACH`, or obsolete `MATCHLOADS` warning. Other diagnostic
  warnings are retained rather than suppressed. Robot source was not edited here.
- Browser verifies the carried combo and replenished loader at the same time.
  Added local-module cache revalidation after observing a mixed-version import
  error. The preview remains on localhost 8767.
- Supply assumes unlimited stock, instant human refill, and assisted vertical
  reach. It is not a measured loading-time, physical-clearance, or legality model.
  Fresh pair identities and carried/placed poses repeat; freely colliding field
  objects may exhibit small solver variation after runtime body insertion.

## Imported robot CAD and live contact preview — 2026-11-03

- Converted the user-supplied `Chassis Copy 1.step` through Open Cascade XDE:
  360 placed CAD leaves, preserved component transforms and colors, roughly
  60 MB GLB. Removed 12 rendered reference pin/cup meshes from the robot display;
  did not alter the original STEP. Source hash is in asset metadata.
- Registered the odometry origin at CAD X +1 inch, Y zero, as confirmed by the
  user (away from the screenshot-identified aligner). CAD +X/intake is treated
  as forward; floor comes from six drive-wheel bottoms. This is not a measured
  whole-robot ground-clearance claim; some CAD hardware extends below that plane.
- Built 302 independent colliders on one preview body: 278 convex plate sections
  preserve both thin, concave aligner halves, plus 24 simplified chassis/motor/
  wheel shapes. The aligner decomposition preserves its 16.6994-square-inch
  tessellated planar area; area is CAD-derived, not a physical measurement.
- Query-only Rapier world follows the recorded robot/object poses. Floor and held
  pieces are excluded. No collision response, contact log, route event, export
  field, or robot-code change. The assumed guided matchloader stop stays separate.
- **69 software tests pass:** 49 JavaScript and 20 Python. Seven new cases cover
  units/origin/floor, aligner convexity/area/thickness, open cutout, shared body,
  clockwise rotation and display offset, chassis gaps, no input-data mutation,
  clearing after moving away, reverse scrub, and held-object exclusion.
- Browser verified the colored assembly, focus view, optional wireframe, red
  drivetrain contact at 0.500 s, and clearing after scrubbing to 0.000 s. Current
  `progSkills` source `3cb8dde9` remains 36 motions and 35.130 s. These are
  simulated events, not physical robot acceptance or scoring evidence.
- Simulator remains at localhost 8767; unrelated 8766 left running. Robot source,
  PROS configuration and Git state were not edited. No flash/commit/push. No
  subagents used in this side conversation; documentation was self-reviewed.

## Dimensioned field and orientation — 2026-11-03

- Located VEX's official CAD archive and reviewed Appendix A v2.1 plus the
  goal, pin, cup, loader, toggle, tape and field-location drawings. Archive
  download was blocked; the implementation is a drawing-based reconstruction,
  not imported STEP geometry. See `FIELD.md` for links and remaining approximations.
- Updated visible shapes, open bores, loader framing, toggle bars, perimeter,
  markings and related simplified collision envelopes. Added nominal metal and
  portable perimeter choices without stretching source placement coordinates.
- Default field-only rotation is 90 degrees CCW. All fixture/object positions,
  orientations and tape transform together; route coordinates do not change.
  Red R-W/R-S now lie beside the current Skills scoring approaches. The custom
  four-pin starting stack follows R-W; IDs retain unrotated drawing names.
- **58 tests pass:** 41 JavaScript plus 17 Python host/UI checks. Added cases for
  the two red goals and loader, rigid rotation of every item, perimeter variants,
  open bore geometry, finite meshes, published heights and UI controls.
- The latest local route acquired a mid-run `setPose()` during this work. Added
  host-only separate physical/controller poses: the call changes odometry, not
  physical ground truth. A regression verifies zero physical teleport and
  independent subsequent integration. No new noise, EKF or wall sensor model.
- Browser checked oblique/top views, configuration, and the full 36-motion route.
  A source snapshot `fae03059` completed with six assisted placements: R-W once,
  R-S five times. These are illustrative assistance outputs, not physical scores.
  Concurrent edits are rejected if source changes during compilation; rebuild
  captures a subsequent consistent snapshot instead of mixing versions.
- Updated preview runs on localhost **8767**, leaving the existing 8766 process
  untouched. Only simulator files were edited here; concurrent robot-source
  changes belong to the main work and were preserved. No flash/commit/push.
- Self-review completed; no documentation agent used in this agent-free side chat.

## Local video recording — 2026-11-02

- Added Recording workspace with the same reparented WebGL viewport, live FOV,
  start/current-time capture, stop/finalize, preview, and local download. No camera
  position/FOV reset on starting capture; copies rendered pixels into a fixed
  1280×720 letterboxed canvas at up to 30 fps. No desktop/webcam/audio capture.
- Duration-aware bitrate hint, 17.5 MB soft cutoff, and two strict final-size
  checks prevent downloads at/above 20,000,000 bytes. Delayed oversized chunks
  fail visibly; video bytes are never truncated to fake compliance. Leaving the
  recording workspace or hiding the browser ends a labeled partial recording.
- **51 simulator tests passed:** 15 Python host/UI and 36 JavaScript tests.
  Nine recording tests cover duration/speed budget, uncropped aspect fit, strict
  cap boundary, WebM/MP4 negotiation, asynchronous final-chunk handling, size
  cutoff, oversized/empty output rejection, errors, restart and track cleanup.
- In-app-browser full Prog Skills recording: 33.680 s source timeline, 34.0 s
  recording, downloaded WebM **1,849,925 bytes**, VP9 at 1280×720, 1,014 decoded
  frames. FFprobe/FFmpeg read the real downloaded file; extracted frames at 5 s
  and 28 s showed the original oblique view and later top view. FOV changed from
  52° to 45° during capture. These are recording tests, not robot evidence.
- Manual stop finalized a separate 16.4 s clip (1.82 MB reported). Fixed a cached
  stylesheet discovered by actual browser inspection, adding versioned asset
  URLs; verified the new tab renders with controls beside the field.
- Leaving for Advanced Metrics and returning finalized a labeled 5.4 s partial
  clip (0.62 MB), retained the download, and stopped playback. Download was moved
  beside the recording buttons so it is visible without scrolling past help.
- Only simulator frontend, tests and documentation changed. No firmware, route,
  physics, dependency, server schema or Git state changes. Self-review performed
  here; no documentation agent was used because this side chat forbids agents.

## Assisted pickup and placement update — 2026-11-02

- Default `nearest-combo` mode consumes every recorded claw close/open call,
  including repeated commands and multiple calls at the same timestamp.
- Closing selects an existing nearest pin/cup pair from explicit cluster groups;
  both pieces follow the grip. No extra pieces are spawned. Single-pin fallback
  is labeled. Out-of-reach assisted pickup is warned, not passed off as physics.
- Opening within the configured 6-inch zone creates a visible illustrative goal
  stack; opening away from goals drops the assembly. Placed pieces are excluded
  from later selection. Reverse scrubbing reads the recorded held IDs/placements.
- Original force-limited contact mode remains selectable and passes its existing
  tests. Neither mode computes official competition points.
- **35 simulator tests passed:** 9 Python host + 4 UI contracts + 9 JavaScript
  metrics + 6 contact physics + 7 assisted-interaction tests. The new tests cover
  selection/exclusion, carry transforms, source-order commands, repeated closes,
  release/drop, successive goal stacking, old-mode reach gates and determinism.
- The current Prog Skills source completed a headless replay with 36 motions,
  6 grasps, and 7 illustrative placements including the configured startup
  preload. These are outputs under assumed assistance, not physical scoring
  evidence or predicted competition points.
- JavaScript syntax checks passed. Browser visual acceptance was **not repeated**
  for this update: the execution sandbox denied binding a localhost preview
  server. No claim of a new visual inspection is made.
- Only simulator files changed. No robot firmware/configuration, Git state,
  motor commands, live USB connections, flashing, commits or pushes were changed.

Restart an already-running simulator server before rebuilding so its Python
settings schema and C++ host adapter load the new mode. The previous browser
inspection sections below describe earlier versions, not this update.

## Goal seating, first-goal stack and translucent cups — 2026-11-02

- Custom setup: N-S starts with four protected, upright pins, the highest piece
  being a pin. Standard preset inventory is still generated separately before
  this explicit user scenario override. First-goal ID/count are editable.
- The robot preload defaults to None so an immediate startup open does not add
  a fifth pin. An explicit Pin/Cup preload is still supported separately.
- The bottom pin center uses the modeled chamfer/opening intersection (about
  0.316 inch above the rim), putting its end inside the depression. Upper-pin
  pitch/nesting remain illustrative and starting stacks are fixed fixtures,
  not proof of contact stability or real-world measured seating depth.
- N-S release orders the combo cup below pin; N-E/other goals retain pin below
  cup. Carry geometry is unchanged; the assisted arrangement is applied at
  release, not an invented wrist command in the robot source.
- Cups use 55% opacity with transparent rendering and depth writes disabled.
  Goal inspection includes recorded pin/cup counts without exposing future
  placements during backward timeline scrubbing.
- **41 simulator tests passed:** 14 Python host/UI + 27 JavaScript interaction,
  metric, physical-model and stack tests. Added checks cover seating geometry,
  exactly four initial pins for both presets, protection from pickup, both goal
  orders, stable recorded initial transforms and the translucent-material wiring.
- Current Prog Skills completed a headless replay with six new placements and
  exactly four pins on N-S in its first frame. These are illustrative results,
  not competition points or evidence of physical success.
- JavaScript syntax checks passed. No browser visual pass is claimed for this
  update. Restart an existing server, then rebuild so Python's cached settings
  and old playback are replaced. No firmware, Git state or live robot changed.

## Passed automated checks

- 7 host integration tests: extracting functions without comments, argument
  validation, drive/lift concurrency using actual C++ controllers, finite 5 ms
  frames, reverse movement, busy lift rejection, unsupported wall-reset partial
  playback, C++ loops, mid-motion hooks/source lines and repeated-run determinism.
- 6 Rapier tests: official-anchor conversion/Skills variant, rear-claw convention,
  gravity/rest, absence of a robot rigid body, open goal bore, open cup throat,
  release behavior and repeated-run transform determinism.
- Existing `tests/test_motion_testing.py`: 17 tests passed, including the real
  instrumented motion-controller regressions. No PID/math/firmware changes.
- Current local Elims and Prog Skills sources both compile/run in the host and
  are selectable/rebuildable in the browser. Their traces contain 18 and 22 motion
  calls respectively. Timeouts remain visible rather than
  being changed into successful arrivals. These outcomes depend on assumed drive
  response and **are not hardware benchmarks**.
- Pickup sandbox executes an actual source function with parallel lift/drive,
  captures a test object and releases it above the test goal. This demonstrates
  the data pipeline; it is not a certified score or robot mechanism simulation.

## Browser inspection

Inspected in the Codex in-app browser at localhost: full 3D field, ghost cube,
object rendering, top/side views, local isolation, source highlighting and release
inspection. Forward/back frame buttons move 5 ms (2.130 → 2.135 → 2.130 s);
first release highlights `manualClaw.open()` in the real source. Local side view
hides distant pieces while retaining the selected goal, nearby objects and robot.
No JavaScript console errors were reported during inspection.

## Isolation

Only new `tools/auton_sim.py` and `tools/auton_sim/` files were authored. The
pre-existing modifications to `src/autons.cpp`, `include/robot/competition.hpp`
and `tests/test_prog_skills.py` were preserved. `Makefile` only selects source
under `src/`; no simulator object is part of firmware. No serial code/device API
is present in the host adapter. No flashing, Git commits/pushes or PID tuning.

## Still provisional

Field object nesting/cluster details, shape contact accuracy, grip offset and
capture window, drive response, lift speed, object mass/friction and force-limited
grasp behavior need measured input. Robot collision and sensor drift are omitted
by design. Hardware-only resets fail visibly. CAD appearance is a later addition.

The documentation self-review was performed locally in this side conversation;
no documentation sub-agent was used because sub-agents are disallowed here.

## UI organization acceptance — 2026-10-31

Five separate review passes were performed by the same assistant, not independent
agents or robot operators. They verify software behavior, not physical accuracy.

### 1. Information organization / first-use review

- Playback exposes the essential pose, carriage top/target and claw command.
- Advanced Metrics contains the six detailed plots; Robot Configuration separates
  read-only geometry from editable assumptions and marks unapplied changes.
- Fixed a discovered discoverability problem: source was below a long event list.
  It is now the first disclosure under Route & code, with its own scroll area.
- General model notes no longer bury timed warnings; timed checks sort by time.
- Future motion outcomes are not shown as if already reached during playback;
  the active-command label says RUNNING before the recorded exit.

### 2. Numerical / data-honesty review

Nine new deterministic metric tests pass: startup/no false zeros, stationary,
forward/reverse, continuous heading across 360°, lift signs, constant acceleration,
curved motion, irregular timing, gaps/duplicate/reversed time, invalid channels,
and short/invalid recordings (several cases share one test).
Units, 100 ms smoothing and simulation-only provenance are visible in the UI.
No backend controller/physics parameter or route was retuned for the graphs.

### 3. Functional browser acceptance

- Next release and ±frame verified: 1.180 → 1.185 → 1.180 seconds.
- Workspace/keyboard tab switching preserves the selected frame.
- Source release highlights line 450; clicking line 441 returns to its 0 s event.
- An EMPTY_GRAB warning jumps to 2.610 s.
- Goal selection and Side view retain local isolation, object physics and ruler.
- Clicking the speed plot seeks both graphs and the common playback timeline.
- 2× playback continues across tabs; Pause stops it.
- An invalid drive scale of 3 is rejected before rebuilding and leaves playback
  intact. Discard restores the loaded settings and clears the pending indicator.
- Rebuilding Elims/Match succeeds (18 motions). Applying a 1-second limit produces
  a labeled partial 1-second playback, not a fabricated successful full route.
  Restoring 120 seconds and Prog Skills/Skills succeeds (22 motions).
- Existing JSON exports remain wired to the unchanged full run/field payloads;
  their controls are now in Overview's Export disclosure (static wiring checked;
  no extra downloads into the user's Downloads directory were created).

### 4. Responsive / accessibility review

Inspected actual browser rendering at 1280×720, 900×800 and 390×844.
No horizontal document overflow on narrow Playback, Metrics or Configuration.
Fixed clipped field fitting at narrow aspect ratios; Fit Field now includes the
field bounds. Graphs stack into one column; settings retain labels and ranges.
Tabs expose selected state, have roving focus and left/right/Home/End navigation.
The timeline has a seconds-valued accessible description; charts have labels and
can also be navigated using the shared timeline/frame controls. Temporary viewport
overrides were reset after testing. This is not a full screen-reader certification.

### 5. Regression / isolation review

**42 automated tests passed:** 7 host integration + 3 UI contract + 9 metric math
+ 6 Rapier physics + 17 existing motion-testing regressions. JavaScript syntax
check passed. Browser error log was checked after the interaction passes.
Only simulator UI, its documentation and tests/package test command changed in
this update. Source routes, PID gains, lift mapping, physics and host facade were
not edited. The three pre-existing robot-file diffs remain untouched.

Remaining limits are unchanged: assumed timing/grasp dynamics, ideal odometry,
no robot collider, provisional field details, and no hardware safety/score verdict.
# Guided matchloader docking — 2026-11-03

Simulator-only update, using operator-supplied robot-center docking position
`(58.8, -11.3)` in route coordinates. Ideal one-inch lateral guide and 15-degree
heading window are assumed, not measured. Contact blocks reverse translation,
centers X, preserves heading and feeds actual travel to the ideal pod model.
The autonomous source's setPose remains the sole odometry reset.

- 42 JavaScript and 20 Python tests passed. Added repeated docking/departure,
  no penetration, no accumulated reset offset, disabled fixture, too-short
  approach, wrong-heading approach, missed lateral guide, and explicit UI controls.
- Latest local Prog Skills source `3cb8dde9` executed 36 motions with 35.130 s of
  playback including the two-second post-route settling window.
- All six matchloader approaches produced contact before their pose reset.
  Physical and estimated centers were `(58.8, -11.3)` at each reset, with zero
  reported position disagreement. No reset-without-contact warnings occurred.
- The second-goal release grip positions were approximately `(47.154, -24.037)`,
  `(47.089, -24.085)`, then three repeats of `(47.089, -24.085)` in field inches.
  The old cycle-by-cycle reset accumulation is absent under this assumed model.
- These are synthetic results, not physical docking, clearance, timing, or scoring
  acceptance. General robot collisions and wheel slip remain unmodeled. Existing
  robot source changes were not edited by this simulator update.

## Routine-adjacent field rotation — 2026-11-03

- Added a 90° CCW field checkbox beside Routine. Skills defaults to 90°;
  Match/Sandbox default to 0°. Explicit advanced overrides remain supported.
- Known Skills/match routine selections select the corresponding field and
  rotation default. Custom/diagnostic routines retain the operator's field.
- Browser verification: switching progSkills to elims selected Match and cleared
  the checkbox; rebuilding produced a 0° field and 19-motion Match playback.
  Toolbar toggling synchronized the advanced dropdown; selecting 180° showed
  the checkbox's mixed state. Discard restored loaded settings.
- 58 JavaScript and 20 Python tests passed, including preset defaults, explicit
  overrides, routine mapping, mixed checkbox state, and toolbar element order.
  JavaScript syntax check passed. No robot firmware, route, PID, or git state
  was changed. Rotation affects simulator field geometry/physics, not route
  coordinates. These checks are software validation only.

