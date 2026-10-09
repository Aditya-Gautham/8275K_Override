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
`codex/pre-team-integration`. Nothing has been pushed or flashed.

The normal PROS Build now uses the team's `src/main.cpp`, `src/autons.cpp`,
LemLib implementation, UI, telemetry, distance tracker and wall-reset framework.
The LemLib PID and motion sources are unchanged from the team commit. Default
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
| Intake / wrist / claw | Not initialized or controlled |

Driver sticks remain left Y forward/back, right X turn, with the same LemLib
curves, deadband, full output and coast response. All three cascade motors run
together at independently signed 12 V with L1/L2. Both held or released means
zero/coast. B reverses **all three** only with L1/L2 released; ignored powered
presses are not queued. X queues a CSV snapshot to a separate writer task.
A/Y/R1/R2/d-pad shortcuts remain inactive. Runtime reversals are not saved.
The remote B/Y/X odometry hotkeys and controller DOWN-to-run shortcut are not
restored. Brain touch selection remains available, but motion is gated.

The read-only CASCADE tab opens at startup. P10's first valid reading is a
software bottom reference; the hardware encoder is not reset. It reports raw
continuous input rotation, relative input rotation and output-equivalent
rotation = relative input / 2. Height conversion is unconfigured with zero
slack compensation. Encoder faults invalidate diagnostics, not manual control;
lost references require restarting fully down. No height limits or presets run.

The team navigation **structure is retained, but not yet enabled**:

- `ODOMETRY_GEOMETRY_VALIDATED` is false, pod offsets are explicitly unknown,
  and the nominal wheel diameter/retained drive dimensions need measurement.
  IMU/pod objects use the new ports, but no odometry/calibration task starts
  until geometry is validated and those devices are healthy.
- `WALL_GEOMETRY_VALIDATED` is false and all four range slots have port 0.
  No port-0 device is constructed. Wall resets return zero corrected axes
  until geometry and odometry are ready. Confirm new range ports, mounts,
  inside wall dimensions and sensor calibration before enabling them.
- Autonomous defaults to **None**. Other routines and touch RUN cannot move
  until navigation is ready. The legacy two-motor lift preset module is
  preserved but excluded; there is no lift-test macro on the selector.
  A separate route-health guard cancels motion on disable or required-sensor
  loss, including while a routine waits for an intermediate motion. Validate
  route fault/disable behavior physically before accepting navigation.
- The team's motor-encoder/IMU `DistanceOdom` comparison tracker is retained;
  LemLib pod odometry remains the motion-control pose. Wall resets can write
  LemLib's pose. No experimental Skills EKF or simulator is in this branch's
  firmware. Future EKF integration should be separate, reviewable commits.

Startup, disable, autonomous entry/exit and driver exit zero the drive and
cascade. Mechanism control has one owner: `src/bringup/cascade.cpp`; no old
wrist/claw owner is linked. `make print-drive-sources` lists the exact source
allowlist. Build with normal PROS Build / `make`, then verify with
`python3 tests/test_drive_bringup.py`. Host checks cover hardware, navigation
gates, all-three reversals, encoder references, firmware isolation and exact
preservation of the team LemLib sources.

Build success is not direction, geometry or clearance validation. Check the
three motors cooperate with brief commands, and stop immediately on binding.
The operator must stop before mechanical limits. Physical navigation and height
calibration remain pending. Existing team/LemLib MIT credits are retained;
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

Conventions everywhere: inches + degrees, field origin at center (+X east,
+Y north), heading 0 = north, clockwise positive. One coordinate system for
match autons AND skills — the old skills-vs-match reset split is gone.

## The two odometries

1. **Pods (LemLib)** — vertical + horizontal tracking wheels + IMU. Drives all
   motion control, exactly like last season.
2. **`distanceOdom` (experimental)** — IMU + drive encoders dead reckoning,
   corrected continuously by the 4 wall-facing distance sensors through a
   per-axis Kalman filter. Never controls the robot; it runs in parallel so it
   can be judged against the pods.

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
4. Buttons / controller: `SYNC` (B) restart both from the same pose,
   `RST` (Y) clear stats, `SNAP` (X) freeze numbers to write down.
   The controller LCD rotates selection / live `d`/`mx` divergence / last
   Drive Diag summary, and mirrors the selector: LEFT/RIGHT cycle the auton,
   UP toggles alliance, holding DOWN ~0.6s fires the selected routine
   (disabled whenever field control is plugged in).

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
