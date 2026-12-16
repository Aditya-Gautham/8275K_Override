# Cascade Breakaway bench test

This lift-only autonomous test measures the command at which the shaft and
estimated carriage first move up and down. It does not move the chassis or
run match mechanisms, and does not install the experimental LQR.

## Setup

This bench build selects `"Cascade Breakaway"` with `COMP_AUTON` in
`include/robot/competition.hpp` and configures PROS upload to Brain slot **1**.
Start a real autonomous period with a competition switch; the Brain RUN
button and driver shortcuts cannot start this test. Restore the intended match
autonomous selection afterward.

Start the robot program with the carriage **physically fully down**. P6 zero
is established at startup, so an estimated bottom reading does not prove
physical bottom if the program was started raised. Confirm at least 30 inches
of upward travel from the starting height, with additional clearance for
settling and overshoot. The estimated 37.5-inch ceiling is not a hard stop.
Keep the mechanism clear and the competition disable switch accessible.

Start [Cascade Scope](manual-cascade-calibration.md) over direct Brain USB
before enabling autonomous. If recording a ruler, use the same carriage
reference as the calibration and keep hands clear during motion.

## Sequence and measurement

1. When stable at the bottom, ramp **up** from +0.25 V, stepping by
   +0.25 V every 140 ms up to +6 V.
2. Record shaft onset after a signed 2° P6 change persists for 40 ms. Record
   lift onset when the signed 2° change and at least 0.12 in of estimated
   height change persist for 40 ms. The ramp holds its voltage during
   confirmation. These are two thresholds on the same P6-based estimator,
   not two independent measurements. Video and ruler readings can corroborate
   actual carriage motion separately.
3. At confirmed lift onset, command zero/Hold, then use the existing
   height estimator and PID family to reposition to **30 in above the
   initial height** (nominally 36.5 in from the floor). That positioning move
   is capped at 6 V. It is not part of the onset measurement.
4. After settling near the upper target, repeat the ramp downward using
   negative voltages, from −0.25 V to −6 V. At confirmed down onset, the
   test commands zero/Hold near the top. There is **no automatic return**.

Scope shows the **Breakaway** phase and signed shaft/lift onset commands.
`samples.csv` records those results, P6 angle, estimated height, and the
logical `command_mv`. In `motors.csv`, `command_mv` is the per-motor request
after reversal signs and `mv` is the motor's reported voltage. Those
diagnostics update more slowly than the commands; compare timestamps, not
just the nearest row. An unset result is not a 0 V onset.

Disable, sensor/motor fault, excessive travel, unstable height, failed
positioning, reaching the voltage ceiling without confirmed lift motion,
or the 14 s timeout can abort the test. The controller clears its powered
command on completion or fault and does not resume automatically. Hold
cannot be relied on after disable or program exit. **Lower the lift manually
under control before shutting down**; don't use shutdown to bring it down.
One partial physical run is documented below; the full up/down sequence
is not yet validated.

## Partial physical run: Scope session 11

Session `0-4456c` recorded an **upward shaft onset at +0.50 V requested**:
P6 changed about 5° while estimated height still read 6.50 in. From the
6.50 in pre-ramp reading, the +4.25 V plateau ended at 6.566 in. The
+4.50 V plateau started at that estimate and reached 6.987 in at
confirmation. Thus **+4.50 V was the first confirmed estimated lift
onset in this run**, not the first detected movement or a universal
physical threshold.

The transfer targeted 36.5 in but plateaued at an estimated **34.694 in**.
By 8.005 s all three motors reported 0 RPM. The +4.75 V logical request
continued through 10.395 s; at the 10.305 s diagnostic read, the three
motors reported +4,380, −4,460, and −3,356 mV, respectively. Those are
reported values with reversal signs, not the requested magnitudes. The
5 s transfer timed out at robot time 10.405 s and output went to zero.
This does not establish the physical cause of the stall.

No downward ramp ran, so there is **no downward onset result**. The
capture gap came after the ramp and transfer-fault evidence. This
record adds no rerun request or firmware changes.
