# Motorized claw commands in autonomous

Include `robot/superstructure.hpp` in the route source.

```cpp
superstructure.claw().intake();
// Later, to release:
superstructure.claw().outtake();
// Next pickup:
superstructure.claw().intake();
```

Both calls are nonblocking. Intake uses the same 12 V to 3 V current-wall
logic as R1: 100 ms of spin-up, followed by 60 ms at or above 1.0 A.
Current feedback is not proof that a pin was captured.

Outtake keeps driving in reverse at 12 V, even at the open stop. There is no
jaw-position sensor or automatic outtake cutoff. Call `intake()` to reverse
and grab again or `stop()` to remove powered output and use HOLD. Route end,
disable, and motor loss also cancel the latch.

The persistent output task writes P3 for both driver and autonomous. R1
still toggles intake; R2 opens only while held in driver.
