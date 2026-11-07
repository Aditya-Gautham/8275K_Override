# Archived R4 recorder notes — default firmware is now the R5 aligner

Independent PROS project, default **slot 8**. Competition firmware remains in its
own project/slot 1. This is a recorder, not an aligner: there is no green accuracy
check yet, and its autonomous/driver callbacks perform no actions.

## Build and download

Open this folder as its own PROS project in VS Code, not the parent project.
The normal PROS Build button then builds the recorder. Alternatively, from the
team repository:

```sh
make -C tools/auton_setup_recorder -j4
```

Upload **this project** to slot 8, checking the displayed name is
`8275K Auton Setup`. Slot 8 is a default, not proof that the slot is empty: change
this project's upload slot if another needed program occupies it. Upload is not
performed by building. The saved `after=screen` opens the serial screen after
upload; it does not automatically run the program. No USB connection is needed
to display a capture, but connect/start the PROS terminal before RECORD to receive
the CSV. This firmware uses a separate `bin/monolith.bin`; competition build
outputs, upload settings and autonomous selection are not modified.

## Use

1. Place the tracking center at **X −6.25 in, Y −16 in, heading 180°** (nose −Y).
   These are the supplied route-frame coordinates; do not silently subtract an
   additional 48 inches. Use the same field references each time.
2. Start the recorder stationary at the reference. It does not command IMU
   calibration, wait for reset acknowledgement, retry or block RECORD on sensors.
   It uses the existing IMU orientation as its baseline; 0 degrees is valid.
3. The **RECORD NOW** screen is available immediately. The first usable
   tracking sample primes the continuous pod/IMU readings at the reference;
   it never resets pose at capture. Start with working sensors at the reference.
4. Roll the robot to the actual desired auton setup and stop completely.
5. Tap anywhere on the single large **RECORD NOW** screen. One immutable snapshot is
   frozen on screen and one CSV header/data record is printed over USB.
6. Keep the program running until the snapshot/CSV has been saved externally.
   Capture storage is RAM only: **stopping/restarting/power loss loses it**.
   A photo of the frozen screen is a fallback if the serial record was missed.
   Restart at the reference position to record again.

Captured fields: target odometry X/Y/continuous heading, field-axis X/Y deltas
and continuous heading change from the reference, raw continuous IMU rotation
and its raw change, signed continuous pod angles, all four actual distance
readings in **mm** with validity/connectivity flags, and geometry/IMU-scale metadata.
Distance values are not startup-subtracted or wall-corrected. This first recorder
takes one sensor snapshot, not an averaged sensor-characterization dataset.
Sensors are read sequentially over a few calls; remain still while capturing.

CSV flags distinguish missing/disconnected/error readings from valid distances;
missing raw values in CSV are blank. The Brain shows raw numbers without any
fault messages. Do not treat a displayed zero as proof of a valid distance.
There is no latched IMU/tracking fault or device-status readiness
gate: usable numerical readings resume updates immediately. SDK error codes are
not integrated as movement. The pose validity flag describes current readable
inputs, not guaranteed rollout accuracy; gaps can reduce accuracy. These labels
never block recording. There is no held-touch suppression. The top line says
**RECORDER R4** to identify this build; if that label is absent, a different
binary is running. The screen changes to RECORDED immediately on capture.

## Isolation, configuration and credits

Only sensor objects are instantiated: IMU, two rotation pods, four configured
distance sensors. There are no drive/lift motor objects or pneumatic outputs.
The recorder does **not** release existing mechanical hold, change pneumatics,
or remove stored pneumatic/band energy. Prepare the robot physically for rolling.
Switching to the competition program invokes that program's normal startup
behavior; its pose/memory does not carry over from this recorder.

Hardware ports, reversal, wheel diameter, pod offsets and IMU scale come from the
team's `include/robot/config.hpp`, except the recorder's back distance sensor is
locally overridden to **P15** in `include/recorder.hpp` (previously P18). The screen,
device construction and CSV metadata use P15. Parent competition configuration
is not changed by this recorder-local update. The source wrappers compile the
repository's actual customized **LemLib** odometry, tracking-wheel, pose and utility
code in place, retaining its source comments/authorship. They do not implement a
second odometry algorithm or invoke LemLib motion controllers. Unused Chassis
methods are discarded by the linker; firmware-symbol tests check this isolation.
Neither successful compilation nor host tests validate physical accuracy.

```sh
python3 -m unittest discover -s tools/auton_setup_recorder/tests -p 'test_*.py' -v
```

Before relying on the capture, check reference pose display, forward/sideways
rollout signs, manual turns, each range label/port, touch capture/freeze, USB CSV,
and missing-sensor/tracking-loss behavior. All autons share this one reference
for now; target values are intentionally unknown until the first physical capture.
