# 8275K — V5RC Override (2026-27)

PROS 4.2.2 + a team-customized [LemLib](https://github.com/LemLib/LemLib) 0.5.2
(MIT licensed — see `LICENSE`). Ported from the Push Back codebase on
2026-08-08; the final Push Back code is preserved in the first git commit.

## Layout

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
