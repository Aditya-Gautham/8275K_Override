# 8275K Auton Setup — aligner R5 (slot 8)

The default firmware is now the **ALIGNER R5**, using the target recorded in
IMG_1843, with the operator's target-Y adjustment to -14 in. The startup reference
remains (-6.25, -16, 180 degrees). It is sensor-only: no drive/lift motors, solenoids, autonomous route,
controller bindings, forced IMU calibration or startup-fault screen.

| Check | Target | Provisional tolerance |
| --- | --- | --- |
| Odometry X | -6.55 in | ±0.5 in |
| Odometry Y | -14 in | ±0.5 in |
| Field heading | 139.32° | ±1° (shortest angular difference) |
| Front, P19 | 158 mm | ±10 mm |

Targets/tolerances are editable in `include/alignment.hpp`. BACK, LEFT and RIGHT are
not initialized, read, drawn or included in readiness. The broken right sensor
cannot prevent green. Front must supply usable 20–2000 mm readings; 9999 is
not an alignment target. Numerical SDK errors do not become position movement.
These provisional tolerances are not independently measured physical accuracy.

## Use

1. Put the tracking center on the **reference spot, (-6.25, -16, 180°)**,
   nose facing -Y (the same spot for every auton).
2. Start slot 8. Tap the auton you are about to run. The list and its start
   poses come from `include/robot/auton_starts.hpp`, which the host tests keep
   identical to `startPose()` in `src/autons.cpp`.
3. Press **START** with the robot still on the reference. A timed run or a
   field autonomous start presses START too. The odometry pose is seeded to the
   reference at that moment; sensors must be reporting (`sensors: OK`).
4. Push the robot. The screen shows current / target / error for X, Y and
   heading, plus robot-relative directions: **PUSH FWD/BACK**, **SLIDE
   LEFT/RIGHT**, **TURN CW/CCW**. The front-distance row is only used when a
   target records one (none of the current autons do).
5. All checks inside tolerance for **500 ms** turns the screen green. Leave the
   robot still, switch to the match program and run the same auton.
   **RESELECT** returns to the list; START from there re-seeds the reference.

## Build/upload

Open this folder as a separate PROS project, or build from the team repo:

```sh
make -C tools/auton_setup_recorder -j4
```

To explicitly upload this project to slot 8:

```sh
pros upload --project tools/auton_setup_recorder --slot 8 --after run
```

Verify the screen says **ALIGNER R5**. Building does not flash the Brain. Slot 8
is not known to be empty; uploading there replaces its existing program. Root
competition configuration/build output and autonomous selection remain untouched.

The R4 recorder remains archived in `src/recorder_r4.cpp`, excluded by the local
Makefile. Its original notes are in `RECORDER_R4.md`. Existing customized LemLib
sources are compiled in place, retaining source/authorship; there is no second
odometry implementation or motion controller in this program.

```sh
python3 -m unittest discover -s tools/auton_setup_recorder/tests -p 'test_*.py' -v
```

Before physical acceptance, verify the initial reference, direction signs, front
label, all four tolerance boundaries, stable green and loss of green when
moved. No physical trials or endpoint-accuracy results are claimed by host tests.
