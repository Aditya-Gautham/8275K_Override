# Motorized claw

Include `robot/superstructure.hpp` in the route source.

```cpp
auto& claw = superstructure.claw();
claw.close();     // R1's close action; current trip can raise the lift.
claw.open();      // R2's open action.
claw.matchload(); // R1's matchload action; does not lower the lift.
```

These calls are nonblocking. Open and matchload use the P2 rotation sensor's absolute angle.
The program does not reset the stored sensor zero. Positive rotation closes
the jaw. The absolute open target of 290° is −70° on the jaw's working arc
through zero.

[Claw motor configuration](../include/subsystems/claw_config.hpp)
holds the angle targets, close voltage and open/matchload PID gains.

- `close()` bypasses PID and commands 12 V when current is below 1 A.
  At or above 1 A, or if the current reading is unavailable, it commands
  3 V. A valid reading below 1 A immediately restores 12 V. Close has no
  angle target or timeout and does not depend on P2.
- `open()` uses PID to target 290° with a 6 V ceiling. It
  stops and holds after settling within ±5°.
- `matchload()` uses the same PID and ceiling, with the configured matchload
  position and its ±2.5° band.
- `close({.liftAssist = false})` uses the same close voltage behavior without
  the automatic lift assist, for routes that explicitly control the cascade.
- In autonomous, full-voltage closing requires an explicit opt-in such as
  Prog Skills' `skillsGrip` (`{.fullVoltage = true}`). A valid 1 A trip
  still triggers lift assist unless the call opts out. Driver tuning does
  not change these autonomous options.

In driver, fresh R1 presses alternate close and matchload. Driver close
commands 12 V throughout; the current trip only triggers lift assist.
Matchload uses the same 6 V ceiling as opening and settles within ±2.5° of
its configured angle. For both PID moves, the angle and speed must be in tolerance for 100 ms
before HOLD; if they cannot settle within 2.5 s, the move stops with TIMEOUT.
R2 requests open; the next R1 requests close. Releases do not cancel a request.

Pressing B returns the cascade to bottom and selects matchload from the
claw's current position. If H is already pressed, the claw can move right
away and the lift does not run. Otherwise, the claw waits for first valid
contact with H. Pressing B again at matchload does not toggle the claw or
restart a move already underway. Standalone L2 and autonomous returns do
not trigger this move.

The persistent output task owns P3 and leaves its brake mode in HOLD
throughout all moves and exits. Loss of angle ends an open or matchload move.
A new jaw command, `stop()`, route end, disable, loss of the driver link,
or a motor fault can end closing. The Brain's
LIFT tab displays the measured angle and motion state. Verify the stored
zero and the direction of angle change on the robot before powered tests.

The first valid 1 A trip schedules one upward PID move to 10 in above
the floor after 200 ms, in driver or autonomous. Current changes on the
same close do not retrigger it. Missing current samples do not count as trips.
Ending the close, taking over with manual lift or B, or replacing the lift
request cancels an assist that has not started.
Call `close()` once per attempt, not in a polling loop.
