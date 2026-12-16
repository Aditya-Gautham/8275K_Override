# Manual cascade calibration with Cascade Scope

Cascade Scope is a passive recorder. It cannot start motion, reset an encoder,
or change calibration. Use the controller's existing L1/L2 lift controls; no
Brain-screen input or reading is required. For isolated manual measurements,
do not press Y; it starts the [driver return](cascade-driver-return.md). Use the
[breakaway procedure](cascade-breakaway-test.md) for autonomous characterization.

## Start recording

From the project directory, run:

```sh
python3 tools/cascade_scope.py --mode record
```

Alternatively, use **Command–Shift–P → Tasks: Run Task → Cascade Scope: Record
Brain USB in Chrome** in the existing workspace. Chrome opens a compact local
Scope page. Connect the laptop directly to the Brain's USB port, not through
the controller. The recorder discovers the Brain and reconnects automatically;
it does not send robot commands. Start it before collecting measurements.

This requires the firmware containing the passive capture module to be built
and uploaded first. Downloading and recording must not compete for the port.
Use the workspace's **Pause USB for Download** and **Resume USB Recording** tasks,
or these commands:

```sh
python3 tools/collect_cascade_test.py --pause
python3 tools/collect_cascade_test.py --resume
```

Wait for the recorder's PAUSED message before downloading. Resuming capture
does not restart or move the robot. Ctrl-C in the Scope terminal stops the
laptop recorder, not the lift.

## Collect useful measurements

1. Choose and describe one fixed point on the moving carriage. Measure that
   same point's height above the floor throughout the test.
2. Start the robot fully down with the intended string tension. Firmware
   establishes the encoder reference at startup; do not restart mid-trial.
3. At the bottom, an intermediate height, and a safe upper height, stop moving
   and record ruler height. Scope records the corresponding P6 angle. Repeat
   the points while lowering to expose slack or direction-dependent play.
4. For a video, include the ruler and the chosen reference point. A visible
   laptop clock/report or controller-button event can help align video with
   recorded command changes; record synchronization uncertainty. The Brain
   display is not needed. Do not shift timestamps just to make heights match.
5. Keep hands clear of the moving mechanism. The current test build sets
   manual L1/L2 to 6 V in both directions. Scope adds no mechanical protection.

**Live** shows P6 position, derived shaft speed, requested and reported motor
voltage, and the old height estimate. Estimated height is not a ruler
measurement. **Pause view** freezes the display without stopping recording or
releasing USB. Connection details are collapsed; the recorder's output goes to
`scope-recorder.log`, not to the Scope task terminal.

A saved section has **Samples CSV** and **Motors CSV** downloads. **More data**
links to metadata, decoded raw records, and **Video / ruler alignment**. Export
annotations before closing that tool. An annotation is an independent ruler
observation, not the old encoder-derived height copied into the test.

## Separate program runs

Each robot-program restart supplies a new firmware session ID. Scope groups
each boot into a run with its own 30-second sections. Restarting the laptop
collector preserves the run numbers and the original data.

- **Live** follows the newest session and section.
- **Recorded runs** lists saved boots newest first. Pick a run, then use
  **Section** if it spans multiple sections. Replay mode starts here and
  never tries to connect to the Brain.
- The run badge distinguishes complete sections, partial captures, and data
  gaps. Counts and technical details are under **Recorder details**.

This update is laptop-only; no additional firmware upload is needed if the
passive capture firmware is installed.

## What is recorded

- P6 continuous raw rotation and signed change from startup, including full
  revolutions; connection/reference validity and software read timestamps.
- Estimated height and speed, derived from the P6 ruler fit and startup
  reference. Use independent ruler readings to check physical carriage height.
- P4/P19/P20 commands, raw motor encoder counts and device timestamps, reported
  position when its units can be converted to degrees, and reported RPM.
- Motor voltage, current, and temperature at 100 ms diagnostic intervals;
  mode, command-write results, and sampling duration.

The target sampling interval is 10 ms. A P6 software poll does not establish
that its internal sensor sample is new; motor timestamps are retained for the
same reason. Raw motor readings remain diagnostic only and are not blended
into the height estimator. Unknown/invalid values and data gaps remain visible.
Velocity plots are derived estimates, not independent measurements of carriage
motion through slack.

## Capture repair and health

The inspected 5,567,552-byte recording contained 377 malformed COBS packets
(the USB framing format) and 71 CRC-invalid records. Corrupt packets contained
missing separators/byte ranges; this was not merely a display problem. On the
saved data, report generation paused the old serial-reading loop for roughly
173–187 ms. That is a demonstrated opportunity for receive-buffer loss, not
proof that it explains every damaged byte. Competing readers or USB/firmware
transport loss remain possible contributors.

The repaired laptop recorder uses a dedicated USB-reader thread and a bounded
8 MiB queue. Parsing, file writes, and report generation run separately from
that reader. Queue overflow is counted explicitly, and the parser discards
partial records across known gaps instead of joining unrelated bytes. Bad
checksums remain rejected. It also claims a per-device advisory lock and requests
serial exclusivity; the Scope server reserves its web port before starting a
collector. These safeguards prevent duplicate cooperating recorders, but other
tools that ignore advisory locking must still be closed or paused.

The status distinguishes fresh advancing samples from a connected-but-stale
stream. Replayed duplicates and report refreshes do not make old samples live.
Each discovery retry clears PROS's cached USB list, so starting Scope before
plugging in the Brain no longer leaves it waiting on the first scan. A detected
port only proves connection; wait for advancing robot samples before testing.
Historic corruption counters are retained; a newly healthy connection does not
erase an old gap. The graphs leave missing/invalid stretches disconnected,
and displayed plot thinning does not remove samples from the saved CSV.

These are laptop-only changes: no new firmware upload is required if the
passive capture firmware is already running. They do not change motors,
calibration, the sampling loop, or autonomous routines. A fresh connected test
must still establish end-to-end capture quality; no software check can recover
bytes already lost after the robot's retained copy has been overwritten.

## Files and recording limits

Files are saved under `logs/cascade-tests/`, with `latest.json` and a `latest`
link for the latest chunk. Each run/chunk contains `samples.csv`, `motors.csv`,
`run.json`, `records.json`, and `report.html`. `received.log` and
`received.cobs` preserve received records and transport data. `sessions.json`
indexes each program session and its sections without moving or deleting the
existing files.

Firmware records automatic 30-second chunks and retains only the current and
previous chunk in RAM. Keep USB connected: a sufficiently long disconnection
can outlast this retention window, and power loss erases untransferred data.
The recorder deduplicates backfill and reports missing records, corruption, and
dropped samples rather than filling gaps with invented values.

The current chunk normally remains INCOMPLETE until its end record arrives.
After the final measurement, remain connected until the chunk containing it
has finished and its report says COMPLETE; allow up to 30 seconds plus transfer
time. Newer idle chunks may already be recording. COMPLETE means the expected
records arrived, not that height calibration or mechanical operation passed.

## Acceptance status

The normal PROS build passed. Software verification passed 17 drivetrain/cascade
checks, the actual driver-loop test, two toggle tests, and 16 recorder/Scope
tests. Buffer and driver tests include address/undefined-behavior sanitizers.
These checks do not establish physical sampling timing; inspect `sampler_us`
and timestamp gaps during the first connected test.

The program-session grouping update passed 11 capture tests and eight Scope
tests, including saved-run selection, stable numbering after collector restart,
and late backfill from an older session not replacing the newest session.

Live hardware capture and the new height mapping still require physical
verification. This workflow adds recording only: no new automatic lift test,
LQR controller, autonomous route, or simulation result is being accepted here.
