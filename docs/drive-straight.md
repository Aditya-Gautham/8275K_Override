# Signed straight-distance motion

## Purpose

`chassis.driveStraight(inches, timeout, params, async)` drives a signed distance
along the robot's current heading. Positive distance drives forward; negative
distance drives backward without first turning the robot around. It reuses the
existing `moveToPoint` translation and heading controllers, motion owner,
timeouts, competition-mode checks and motor-output safeguards.

The current hand-tuned Prog Skills use is:

```cpp
chassis.driveStraight(6, 1000); // Forward six inches; hold the starting heading.
```

The original implementation replaced a four-inch point calculation whose target was behind the robot
while its options still requested forward travel. The new call states the
intended backward motion directly with `driveStraight(-4, 1000)`. Subsequent
operator route tuning changed the active call to positive six inches. Preserve
that route choice; positive distance is forward, not backward. No controller
gains were retuned for this method.

## Target and control model

The wrapper captures the starting compass pose once. In this coordinate system,
heading 0 points along field +Y and positive heading turns clockwise. With
starting pose `(x0, y0, theta)` and signed distance `d`, it constructs:

```text
target_x = x0 + d * sin(theta)
target_y = y0 + d * cos(theta)
```

It selects forward travel when `d >= 0`, reverse travel when `d < 0`, forces
`chasePoint = false`, and passes the fixed target to `moveToPoint`. Caller
values for `forwards` and `chasePoint` are therefore intentionally ignored;
the other move parameters retain their normal meanings. If the requested
distance is zero, the current heading is kept rather than deriving a bearing
from `atan2(0, 0)`.

The same captured compass heading is stored in `params.lockedHeading`. A
scripted call copies it into the motion request as `holdHeading` plus
`target.heading`, and the motion worker restores it before starting the
controller. The fixed line therefore remains tied to the original snapshot
even if ownership acquisition or drivetrain coast changes the reported pose
before the worker begins.

Fixed-line mode projects the target-to-robot displacement onto the original
travel line. That signed projection drives the translation error and changes
sign after the robot crosses the endpoint. Its magnitude supplies remaining
distance for motion hooks and clamping, while the signed value controls
settling and early exit. Reverse travel compares the robot's adjusted travel
heading to the backward path direction, so the physical nose holds its starting
heading.

Accumulated travel for the slowdown calculation is also the sum of the
absolute projected increments along that original line. Sideways odometry
movement is not counted as forward travel and therefore cannot trigger
distance-based clamping early.

Sideways displacement does not rotate the target bearing, inflate remaining
distance or produce cross-track correction. This prevents a short straight
command from curving toward a moving point bearing, but it also means the move
does not recover lateral slip. Heading feedback remains active throughout.

## Current limitations and validation

Completion still uses the existing translation exit conditions; there is no
separate final-heading settle requirement. The current 1-inch small and 3-inch
large translation exit bands are significant relative to a four-inch command,
so the robot may stop short while still satisfying an existing exit condition.
Those gains and exit bands were deliberately not retuned in this change.

The final firmware build passed, along with 39 focused host tests: 17 motion,
15 drive, 2 results-UI, 2 Skills-reset, 2 reset-notice and 1 wall-localizer
test. Motion coverage includes explicit heading retention through output-owner
acquisition and projected-distance accumulation that excludes sideways travel.
These tests do not establish physical endpoint accuracy.

Simulation evidence is pending in
`tools/auton_sim/runs/drive-straight-validation/`. Do not claim the motion is
validated until the generated trace confirms the signed direction, bounded
heading correction and absence of a large curved path. Hardware acceptance is
also pending: measure actual travel, lateral deviation and heading change in
both directions, record the motion exit reason, and verify that disable still
removes drivetrain output immediately.

The optional full Rapier object stage exceeded its 90-second host limit. That
does not invalidate the controller-only motion trace, but it means this work
makes no object-interaction or physical-clearance claim.

## Credits

This is a project-specific wrapper and fixed-line extension around the retained
LemLib chassis controller. Preserve the repository's MIT license, LemLib/Liam
Teale attribution and existing source comments. Students should understand and
physically validate the behavior before using it in competition.
