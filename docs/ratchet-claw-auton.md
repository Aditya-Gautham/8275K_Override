# Motorized claw commands in autonomous

Include `robot/superstructure.hpp` in the route source.

```cpp
superstructure.claw().intake();
// Later, to release:
superstructure.claw().outtake();
// Next pickup:
superstructure.claw().intake();
```

Both calls are nonblocking. Like R1, `intake()` commands 12 V throughout.
After 100 ms of spin-up, 60 ms at or above 1.0 A confirms a capture event
without reducing the voltage. High current is not proof that a pin was
captured. Each `intake()` clears the previous confirmation, so call it
once per attempt, not in a polling loop.
If current feedback is unavailable, intake still commands 12 V, but capture
confirmation and the related lift assist cannot occur.

Solo AWP also uses `superstructure.claw().intakeOverride()`. It commands
the same 12 V but skips capture detection and does not trigger the cascade
lift assist. Avoid leaving either command powered against a stalled claw.

Outtake keeps driving in reverse at 12 V, even at the open stop. There is no
jaw-position sensor or automatic outtake cutoff. Call `intake()` to reverse
and grab again or `stop()` to remove powered output and use HOLD. Route end,
disable, and motor loss also cancel the latch.

The persistent output task writes P3 for both driver and autonomous. R1
still toggles intake; each R2 press opens at 12 V for one second in driver,
then stops in HOLD. Releasing R2 early does not shorten the pulse.

A confirmed intake schedules one ascent in driver or autonomous after 200 ms.
The target is 8 in above the floor, about 2 in above the calibrated bottom.
Claw voltage stays unchanged; the delay does not pause route or driver
execution. The lift uses the upward PID and never
moves down for this assist. Opening or stopping the claw cancels a pending
assist. Manual lift/B, explicit autonomous lift requests, and an active
toggle alignment take priority; a skipped assist is not retried.
