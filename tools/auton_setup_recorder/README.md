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

1. Put the tracking center at **(-6.25, -16, 180°)** using the same field
   reference as the recording; nose faces -Y. These are the supplied route-frame
   coordinates, not an instruction to subtract another 48 inches.
2. Start slot 8 there, briefly stationary so the initial sensor baseline is taken.
   The display opens immediately; there are no buttons or calibration waits.
3. Push/turn toward the target. Each row shows **current, target, current-minus-
   target error** and is red outside tolerance or green inside it. Heading error
   wraps correctly through 0/360°. Translation errors use the field X/Y axes.
4. All four checks must stay in tolerance continuously for **500 ms**. The screen
   then flashes bright green for 200 ms and stays green/ALIGNED. Any required
   check leaving tolerance removes green immediately at the next display update.
   There is no retained pass after the robot moves out of range.
5. Leave the robot still and switch to competition firmware. **Pose is not
   transferred between programs.** The competition routine initializes its own
   intended starting pose in its own coordinate frame; do not copy these numbers
   into a tuned route unless the frames agree. That integration is unchanged. Its startup
   pneumatics may move mechanisms, so verify switching programs does not disturb
   setup. This tool does not remove stored air/band energy or motor HOLD settings.

The evaluator runs every 10 ms and the display refreshes every 100 ms. Sensor
errors only make relevant comparisons red; they do not open a fault screen or
lock the UI. A red/green comparison is advisory, never a motor command. Front
alone does not establish complete absolute 2D pose; X/Y and
heading depend on the manually established initial reference and odometry.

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
