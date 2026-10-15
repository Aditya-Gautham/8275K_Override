# Swing benchmark

The default selection has returned to `Elims Opener` (index 5); `Swing Benchmark`
remains available at registry index 12. Existing
indices, Elims hand-tuned motion arguments, mechanisms and driver bindings are
unchanged. Only enabled autonomous dispatch can execute the benchmark; startup
and driver control cannot launch it.

The standalone routine seeds odometry at `(0,0,300 degrees)` and runs the exact
call present in Elims at implementation time:

```cpp
chassis.swingToHeading(180, lemlib::DriveSide::LEFT, 1000, {.maxSpeed = 127}, false);
```

LEFT means the left side is held stationary while the right side moves. AUTO
direction chooses the 120-degree counterclockwise swing from this seed. The
seed is a repeatable benchmark setup, not a claim that Elims physically reaches
300 degrees before its swing. Place the robot with clearance for the full
pivoting footprint; the robot center necessarily moves during a swing.

No claw or lift commands are issued by the benchmark. Existing autonomous-entry
cleanup still stops cascade commands. Final odometry heading/X/Y are captured
on the controller screen; compact Brain RESULTS shows SWING, its locked side,
and GOOD/TIMEOUT/FAULT (RUN while active). Detailed exit reason and heading error
remain in MotionResult, not the compact screen. GOOD means a configured exit,
not verified physical accuracy.

## Ownership integration

The direct swing call publishes an owned `Swing` request to the same persistent
motion worker as Point/Turn/Pose. It executes synchronously in scripts, uses
bounded lock acquisition and releases the lock by scope cleanup. Unmanaged
async invocation is rejected rather than spawning a reference-capturing task.
The legacy swing controller's angular math and normal angular gains (selector
0) are retained; no numerical PID retuning or new angle selector is introduced.
Max 127 remains a ceiling, with the original PID/slew/settling behavior.

The persistent drivetrain output task is the sole motor/brake writer for this
motion. It sets the locked side to hold, brakes that side, commands only the
moving side, and restores its prior brake mode on exit, disable/cancel or driver
handoff. It keeps existing autonomous/sensor/generation checks. Swing errors,
timeout and cancellation are recorded through the common result interface.
Optional telemetry recognizes SWING and includes locked_side (0 left, 1 right);
CSV remains disabled. LemLib source credits and MIT license are retained.

## Validation

Host checks execute the actual swing source with fake time/pose: left/right
output isolation, direction signs, small/large settle, early exit, timeout,
disable/cancellation, sensor/numeric faults, bounded acquisition, lock cleanup,
and direct-call request copying. Selector/ownership source checks cover default
registration and the unchanged Elims call. These are not physical robot trials.

Physical acceptance remains pending: verify the left side holds, right side
cooperates, final nose heading and measured center displacement, disable stop,
and driver brake behavior after the test. No automatic flash/commit/push.
