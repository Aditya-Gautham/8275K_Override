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

The 3 V hold is not a one-way latch. The current keeps being checked on every
output tick (5 ms). If it stays below `retentionReleaseMa` (250 mA,
provisional) for `retentionReleaseConfirmMs` (100 ms), the jaws are turning
freely again, so intake goes back to 12 V with a fresh spin-up window and can
trip again. A grip stalls the motor and draws more than that at 3 V, so it
keeps holding. Tune the threshold from the LIFT tab's mA reading while it
shows RETAIN: it must sit below the stalled draw at 3 V and above the
free-running draw, or the claw will pulse between the two voltages. Setting
`retentionReleaseMa` to 0 restores the old latched behaviour.

`superstructure.claw().intakeOverride()` is the same intake with the current
logic switched off: 12 V the whole time, no drop to 3 V, until `intake()`,
`outtake()`, `stop()` or the route ends. Use it for a grab that must squeeze at
full power. It stalls the motor at 12 V against a pin, so keep it short and
follow it with a plain `intake()` to hold.

Outtake keeps driving in reverse at 12 V, even at the open stop. There is no
jaw-position sensor or automatic outtake cutoff. Call `intake()` to reverse
and grab again or `stop()` to remove powered output and use HOLD. Route end,
disable, and motor loss also cancel the latch.

The persistent output task writes P3 for both driver and autonomous. R1
still toggles intake; R2 opens only while held in driver.
