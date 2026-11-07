# Move-to-point near-target heading hold

## Decision

The customized LemLib `moveToPoint` controller previously recomputed the
bearing to the target throughout the move, then forced heading correction to
zero inside 6.5 inches. On hardware, that could leave the robot following its
current tangent near the endpoint even while translation control was still
active.

The revised controller keeps the existing point-seeking behavior until the
robot first enters the 6.5-inch near-target region. At that first entry it
latches the current **travel bearing** to the target and uses that fixed bearing
for heading control until the motion exits. Moving back outside the region or
passing the target does not clear or replace the latch. The heading PID remains
active; there is no longer a near-target command that sets its output to zero.

Forward motion compares the latched travel bearing with the robot's front.
Reverse motion retains the existing convention and compares it with the
robot's adjusted travel heading (the robot heading plus 180 degrees). If a
move starts exactly at its target, the controller keeps the current adjusted
travel heading instead of asking `atan2(0, 0)` to choose an arbitrary bearing.

Only the heading target is latched. Translation still uses the live bearing
from the current reported pose to the point. Its projected error can therefore
change sign after the robot passes the target and request a correction in the
opposite direction.

## Scope

This is not an explicit final-heading feature. `moveToPoint` still has no final
heading argument: it holds the approach bearing observed at the 6.5-inch
boundary. A route that requires a particular final orientation must still use
a separate turn or a motion primitive with an explicit pose target.

The change does not alter:

- route coordinates, timeouts or per-move arguments;
- translation or heading gains, output limits, slew or minimum-speed behavior;
- projected translation exit bands, settling times or early-exit rules;
- Point/Turn chaining policy;
- disable, sensor-health, generation or drivetrain-output ownership checks.

For `chasePoint=false`, the controller already uses the move's fixed path
bearing; removing the old heading cutoff simply allows that existing heading
target to remain controlled near the endpoint.

## Expected benefit and limits

The latch separates two jobs near the target: live geometry continues to tell
translation whether the point is ahead or behind, while heading control stops
rotating its own target as the robot crosses or circles the point. This should
make the last part of a move easier to reason about and prevent the deliberate
loss of steering inside 6.5 inches.

It does not recalibrate odometry or validate tracking-wheel slip, drivetrain
response, an incorrect `setPose`, or field contact. The endpoint rule still
settles on projected error rather than true Euclidean distance. If the reported
pose is wrong when the latch is captured, the held bearing is wrong too. A
large heading correction can also consume part of the available mixed drive
output, so speed and endpoint behavior still require physical evidence.

## Host verification and pending hardware tests

The following checks passed using the real controller source with synthetic
pose inputs (not a physical robot model):

1. A forward move latches the first near-target bearing and continues producing
   heading correction inside 6.5 inches.
2. A reverse move uses the adjusted travel heading and does not reverse the
   intended heading-error sign.
3. Leaving the near-target region or overshooting does not relatch the heading,
   while the live projected translation error reverses sign after passage.
4. Starting exactly at the target remains finite, keeps the current travel
   heading and reaches a normal settle rather than generating an arbitrary
   turn.
5. `chasePoint=false`, timeout, cancellation, sensor fault, early exit and
   chained output handoff preserve their exit/ownership behavior. Fixed-line
   mode now also retains steering feedback near the target.

`test_motion_testing.py` passed all 17 tests, including the sanitizer-backed
controller cases. `test_drive_bringup.py` passed all 15 driver/subsystem
regressions. The normal `make -j4` PROS build succeeded. No firmware was flashed
as part of these checks.

Hardware acceptance is pending. Test one affected leg in a clear area before
restoring or evaluating a longer route. For each forward and reverse trial,
record the motion exit reason, reported start/end pose, physically measured
endpoint, near-target heading behavior and any oscillation or abrupt steering.
Repeat unchanged trials before comparing endpoint consistency with the prior
controller. Verify disable stopping separately. The currently block-commented
center-goal/toggle section cannot provide hardware evidence until it is
deliberately enabled.

## Credits

This is a team modification of the repository's vendored LemLib motion
controller. Retain the root MIT `LICENSE`, its Liam Teale/LemLib contributor
credit, and the existing source comments. Students must understand and
physically validate the retained and modified behavior before competition use.
