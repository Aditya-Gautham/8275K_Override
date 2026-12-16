# Cascade: first Y return test

Start the program with the lift physically down. The reference is the black
carriage tab by the ruler, measured from the floor. P6 reads zero relative
degrees at startup and counts up on ascent. The previous map's broad, flat
6.50 in region masked changes in P6. The base map keeps 6.50 in at zero and
rises linearly to the IMG_1988 calibration at about 375.21° (the lowest raised
ruler observation used in that fit). Above that join, the base line is
`2.1338 + 0.01968435 * P6_relative_deg` in inches. The lower base line also
continues below zero for signed debugging; it is not a physical height limit.

The correction now reduces the fit-derived subtraction by up to **2.325 in**.
It is zero at and below startup zero, increases linearly up to **+222°**, then
stays at 2.325 in. The wider ramp keeps the correction smaller than the
original subtraction near zero. Above the 375.21° join, the remaining full
subtraction is about **2.04 in**, down from 3.29 in. The upper slope is unchanged
and the correction is not reapplied on every reversal.

The previous 1.075 in adjustment averaged two reported indicated-to-ruler
differences: 8.00 to 9.00 in and 30.85 to 32.00 in. The additional 1.25 in is
the low end of the latest reported 1.25–2 in under-reading. These are provisional
adjustments, not direct slack measurements. P6 still cannot tell if the lift
was physically above bottom when the program assigned its 6.50 in reference.
Check the new map against the same ruler reference before relying on it.

Y starts a driver-only return. The existing PID runs with integral disabled, the
normal 12 V downward ceiling, no forced minimum, and a 5 s timeout. The extra
6 V cap was removed after the banded lift was reported to stop short. The
proportional gain then increased from 0.8 to 1.2 V/in so Y requests more voltage
even near the bottom. Integral remains off and the derivative gain stays at
0.12 V per in/s. The first estimated
height within 0.35 in of the 6.5 in target stops the move. Driver Y uses HOLD at
zero output and never commands upward corrections. L1/L2 cancels Y; a held Y
does not retrigger. Manual lift voltage, claw controls and scoring gains are
unchanged. A fixed-height autonomous target below 6.5 in now stops at the new
bottom; claw release thresholds at or below the scoring stop band are rejected
and require separate route review. Y's tolerance and timeout did not change.
With the height correction, descending into Y's 0.35 in
band nominally occurs at about **+19°** rather than **+25°** relative to startup.
Y and other height-based actions can therefore stop or trigger at a different
physical point near bottom. Bench validation is still pending.

For the first test, with the lift unloaded and the workspace clear, start Scope,
confirm 6.5 in at startup, and raise a few inches with L1. Release L1, then tap Y.
Record the lowest and final physical ruler readings, whether the lift stops
short or contacts the bottom, and the final encoder estimate. Scope records
`DRIVER_HOME`, target height, signed voltage, position, and speed. Test L1/L2
takeover at a clear height before trying a larger descent. Do not infer a
physical accuracy guarantee or safe end-stop speed from the software stop
tolerance.
