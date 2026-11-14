# Four Pin → Prog Skills handoff

`progSkills()` begins by calling `runFourPinSkillsOpener()`. That helper runs
the existing `fourPinStack()` routine, waits for its last pending/executing
chassis motion, then restores `motiontest::asyncMotions(false)` before the
original Skills steps continue. The standalone Four Pin routine is unchanged.

## Position and configuration

- Four Pin supplies the combined route's starting pose: **(7.8, −14.5, 215°)**,
  in the existing route coordinate frame. The existing armed setup-pose
  override still takes precedence.
- Skills no longer seeds its former **(33.5, 0, 90°)** starting pose. There is
  no second pose reset or pod synchronization at the handoff. The same live
  odometry X/Y, heading, and pod tracking continue into Skills; the robot is
  not assigned Four Pin's nominal endpoint.
- Four Pin uses asynchronous chassis calls so its mechanism actions can run
  during driving. `waitForScriptMotions()` covers both queued and executing
  motion before Skills takes over. Skills then uses synchronous chassis calls.
- Each Skills move still supplies its own coordinates, PID selector, speed
  limits, and timeout. These settings are request-specific, so Four Pin's
  settings do not become Skills defaults. This change does not retune gains.

## Mechanisms and stopping

Four Pin's final cascade request to 18 inches may still be running when the
chassis handoff completes. The helper does not wait for cascade height or
cancel that request; the existing Skills mechanism calls take over normally.
The claw and toggles retain their commanded states until the next explicit
route command. Skills currently starts by replacing the lift request with
its lowering request before driving to the docking point; it does not add
an extra claw-open command at the handoff.

The helper returns false if the autonomous motion context is no longer
allowed or the motion wait is interrupted. Skills then returns without
starting its remaining steps. The asynchronous setting is restored after
the wait even if that wait fails. This does not make ordinary motion timeouts
abort the route; existing worker timeout policy is unchanged.

No startup or driver-control launch path is added. Autonomous enable,
disable/cancellation handling, and the drivetrain's existing output ownership
remain in force. Selected auton remains **Prog Skills**, upload slot **1**.

## Validation and next physical check

The current active route contains **18 Four Pin motions + 37 Skills motions =
55**, within the runner's 64-motion results capacity. Recheck this count when
adding steps. The count is not a runtime estimate.

Validation completed for this change:

- Normal PROS firmware build passed.
- Three handoff regressions passed, including the production helper compiled
  with host stubs and address/undefined-behavior sanitizers.
- Seventeen motion regressions and two wall-reset regressions passed.
- Before importing Four Pin revision `32b4d4d`, the combined host dry run
  completed with exactly one pose initialization. Its illustrative elapsed
  time was 56.31 seconds with collisions disabled; this is historical
  simulation evidence, not timing for the updated route or the physical robot.
- The older Skills suite still has its pre-existing registry assertion
  failure: 16 registered routines versus its stale limit of 15. The other
  three tests passed; this change does not modify that assertion or the UI.

A successful build or host test does not establish physical accuracy or clearance.

On the robot, stage at the Four Pin start, verify the transition from its
actual ending pose to Skills' first docking target, and measure the complete
run duration. The combined route has **not** been physically validated or
shown to fit the Skills time limit. Student observations and tuning decisions
should be recorded after testing; none are inferred here.
