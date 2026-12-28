# Drive Motor Bench

This is a wheels-off-ground check, not an autonomous route for matches. It
commands the same forward voltage on both sides through the normal drivetrain
output owner. It does not use odometry, PID, or the lift or claw.

1. Secure the chassis on a stable stand with all wheels clear. Keep hands,
   cables and tools away from wheels and gears. Keep the competition switch
   accessible; do not hold the robot while running the test.
2. On the Brain's **SELECT** tab, use **PREV/NEXT** to find **Motor Bench**
   and tap it while disabled. If the selector is compile-time locked, use
   `COMP_AUTON = "Drive Motor Bench"` for a dedicated bench build instead.
   Enable autonomous from a competition switch. Brain RUN, driver entry,
   and driver shortcuts cannot start the bench routine.
3. The drive ramps to **10.5 V in 400 ms**, holds for **5 s**, and then
   commands zero. Disable or disconnect stops the pulse. Missing telemetry,
   hardware overtemperature, driver electronics faults, or a failed motor
   write can end it early. Wait for the wheels to stop before touching them.
4. Read the retained report on **MOTORS**. For a copyable six-row report,
   open a PROS terminal over direct Brain USB before running. The USB report
   is printed only after the output stops, and includes starting and peak
   temperature, fault bits, and the number of usable samples. If the field
   ends autonomous mid-run, check the Brain for partial results.
5. Restore your match auton selection before field use.

RPM, applied voltage, and average/peak current are compared on the high-voltage
plateau, after a brief spin-up. Temperature and faults include the ramp.
`CHECK` flags a relative RPM or current outlier, not a failed motor.
Compare the 5.5 W middle motors only to one another. A sustained difference
can also come from gearing, drag, or wiring; a short unloaded run cannot
rule out a motor that only fails under load.
