# Five-pin Skills: matchloader distance resets

The five-pin route runs the calibrated resets after the drive stops at each
of its last two matchloader pickups. The right sensor (P5) corrects **X only**;
the rear sensor (P10) corrects **Y only**. Neither changes heading. Each reset
can be rejected independently and does not abort the route. The Brain's reset
history shows the applied position and correction, or why a reading was skipped.

| Sensor | Lens offset (right, forward), inches | Bearing | Reference range |
| --- | --- | --- | --- |
| Right, P5 | (5.0625, 2.75) | 90° | 179 mm |
| Rear, P10 | (-4.6875, -1.375) | 180° | 220 mm |

Both readings were taken at route pose `(58.75, -13, 0°)`. For the wall
calculation, that is field pose `(58.75, -61, 0°)`. The helpers average valid
samples, account for the lens mount and current heading, and reject readings
outside the configured range, pose and angle limits. These calibrations apply
to this dock, not to arbitrary field locations. The general wall localizer
remains disabled.

The checked-in PROS project selects Prog Skills, slot 1. Before relying on
corrections, confirm both beams see their intended walls when docked and check
the applied deltas against a measured pose.
