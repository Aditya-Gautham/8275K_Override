# Prog Skills matchloader distance resets

> **Current lab status:** All autonomous `wallReset()` call sites are
> temporarily line-commented for odometry-only route testing: the Solo AWP
> call and all seven Prog Skills calls, including those already inside the
> route's block-commented section. The helper and its RIGHT P17-only mask are
> retained for later use. The design and evidence below are historical until
> the team deliberately re-enables the calls.

## Retained design and scope

The retained Prog Skills design replaces hard-coded matchloader X/Y pose
overrides with the existing `wallReset()` helper. Route targets, PID gains,
ports, mechanism commands and scoring delays are otherwise unchanged.

When re-enabled, each reset follows this order:

1. The preceding move finishes through the normal drivetrain-output owner.
2. The existing 200 ms pause runs through cancellation-aware `waitAuton()`.
   If autonomous is no longer allowed, the route returns instead of resetting.
3. The route calls `wallReset()` only when `motiontest::stopped()` confirms the
   worker's zero-output acknowledgement. These calls select only RIGHT P17,
   which the operator confirmed sees bare wall at the loader stop. BACK P18 is
   deliberately ignored.
4. If no axis passes the sensor and correction gates, the route keeps the
   existing odometry estimate. There is no hard-coded X/Y fallback.
5. The route rechecks motion permission immediately after the sensor read and
   returns before the claw or lift can act if autonomous was disabled.

`stopped()` confirms commanded drivetrain output is zero; it does not measure
physical velocity. The 200 ms pause is therefore still the route's coast and
contact-settling assumption, not proof that the chassis has stopped moving.

## Coordinate conversion and sampling

The Skills route uses a local frame whose Y origin is 48 inches south of the
field-frame origin:

```text
field Y = route Y - 48
```

`wallReset()` temporarily converts the reported pose into that field frame,
performs the wall calculation, then converts any accepted Y result back into
the route frame. X uses the same value in both frames. The robot's IMU heading
is retained.

The loader reset selects only RIGHT P17. It takes three samples at 10 ms
spacing, so the median has two 10 ms delays and takes roughly 20 ms plus device
and computation time. BACK P18 is not read and therefore cannot reject one of
these route resets. This sampling follows the existing 200 ms settling pause
rather than replacing it. P18 remains configured for other wall-localizer
users; this decision changes only the Prog Skills matchloader reset mask.

At the intended loader pose, where heading is near 0 degrees, RIGHT P17 faces
the side wall and supplies an X observation. The reset can therefore correct X
while Y continues from tracking-wheel/IMU odometry. The localizer ray-casts at
the robot's actual heading, however, so the axis inferred from the right sensor
depends on which wall its beam reaches. Do not treat RIGHT as a guarantee of an
X correction at every heading.

Only these Prog Skills loader calls pass `clearWallVerified=true`. That flag
records the operator's observation that the selected right beam sees bare wall
at this specific stop. It bypasses the stale modeled Toggle, loader and goal
obstruction gates for that beam. It does not change the field bounds, sensor
mounts or ray geometry, and the default remains `false` for all other callers
and positions.

Every reading still passes through the shared wall-localizer filters:

- installed device and usable range;
- the V5 confidence threshold when the confidence API returns a value;
- a consistent wall across the sample majority;
- beam-incidence geometry;
- off-field rejection.

The existing confidence API error behavior is unchanged: `PROS_ERR` bypasses
the low-confidence comparison rather than making the reading invalid by
itself. Do not describe every unavailable confidence value as rejected.

## Brain RESULTS reset history

Each `wallReset()` publishes one compact record to the bottom of the Brain
RESULTS page. The motion table still shows eight rows per page with tighter row
spacing. Reset history has its own `<` and `>` buttons, independent of the
motion-page PREV and NEXT buttons. It follows the newest reset until the
operator browses backward; browsing forward to the newest entry restores
automatic following.

The first reset line shows its index and outcome: `XY`, `X only`, `Y only`,
`NO CHANGE` or `SKIPPED`. Compact rejection reasons follow when applicable,
for example `R:N/A`, `R:RNG`, `R:CONF`, `R:ANG` or `R:JUMP>6`. `JUMP>6` means
the sensor median passed the observation gates, but the coordinate it implied
would have changed that axis by more than the route's 6-inch guard. `NO CHANGE`
means the reset had no rejected sensor but neither axis changed enough to be
applied. If one axis changes and the other valid axis does not, the outcome is
`X only` or `Y only`. An unusually long reason list is deliberately shortened
on screen with `...` so it cannot overlap the reset buttons.

The second line shows the resulting route-frame position and the correction
actually applied, in inches:

```text
XY=(x,y) d=(deltaX,deltaY)
```

The full position-and-delta pair fits on screen for coordinates inside the
normal field bounds.

A rejected axis keeps its previous coordinate, so its displayed applied delta
is zero. These values and reasons come from the exact median observations and
the final axis decisions already made by the reset; the history performs no
fresh sensor reads and does not change reset control behavior.

Up to 64 entries are retained for the current motion-test run, including after
disable. A new run clears the prior run's history. If the nonblocking producer
queue loses an event, or more than 64 entries cause an older displayed entry to
be evicted, the RESULTS footer reports those counts. The controller warning was
removed; normal controller telemetry remains unchanged.

An inferred axis is applied only when its proposed change is no more than the
existing 6-inch guard. Any axis not supplied or accepted continues from
tracking-wheel/IMU odometry. At the intended near-0-degree loader pose, that
means an accepted right-sensor reset changes X only and preserves Y.

## Limits and safety notes

This change does not correct heading drift. The clear-wall exception relies on
the loader stop remaining physically clear: a Cup, Pin, robot or unexpected
surface can still produce a plausible reading because the modeled obstruction
gates are deliberately bypassed there. Range, available confidence, incidence,
median consistency and the 6-inch correction guard remain active, but none is
a general object detector. The operator's bare-wall observation does not yet
establish mount accuracy, range accuracy or repeated reset accuracy. No field
geometry value was guessed or changed for this decision.

The cancellation-aware 200 ms wait occurs before sampling. `wallReset()` checks
motion permission before it starts, but its existing median loop does not poll
competition state between individual samples. If disable occurs during the
roughly 20 ms reset, the drivetrain remains stopped by the output owner and
the helper can finish its current read. The implemented permission check
immediately after every call then returns before later mechanism actions.

The local autonomous simulator deliberately does not invent a distance-sensor
or wall-reflection model. Calling `wallReset()` there reports the unsupported
operation and can terminate that simulated route. Use wall-localizer host tests
for math/filter behavior and robot logs for the actual reset; do not interpret
a simulator error as a firmware failure.

## Verification plan

Before the right-only sensor selection change, the normal firmware build
completed with `make -j4` after adding the required explicit `<cstdint>`
include. All 39 focused tests for that previous BACK-plus-RIGHT version passed:

- 17 `motion_testing` tests;
- 15 `drive_bringup` tests;
- 2 `distance_reset_notice` tests;
- 2 `motion_results_view` tests;
- 2 `skills_wall_resets` tests;
- 1 `wall_localizer` test.

The reset-history tests ran with AddressSanitizer and UndefinedBehaviorSanitizer.
The results-view tests include layout assertions that the compact eight-row
motion table, reset history and controls do not overlap.

For the RIGHT-only mask before the calls were disabled, the firmware build
succeeded and all five focused tests passed: two Skills call-site tests, two
reset-telemetry tests and one real-source wall-localizer test. The
wall-localizer test covers RIGHT-only sampling, no BACK reads and unchanged Y
at the intended near-0-degree heading.

For the current all-calls-commented state, `make -j4` succeeded and both updated
Skills call-site tests passed. This firmware has not been flashed for this
change. Automated checks do not establish physical reset accuracy, the
rendered Brain-screen experience, motor behavior or a real disable-during-read
trial.

Static and host checks should verify:

1. No autonomous routine contains an active `wallReset()` call, and all seven
   Prog Skills reset sites remain explicitly line-commented for easy review.
2. No hard-coded matchloader X/Y fallback remains in those reset locations.
3. Cancellation during the 200 ms wait prevents the reset and later route work.
   Cancellation during the sensor read prevents later mechanism work when the
   reset returns.
4. Zero or one accepted axis preserves the other coordinate and retains the
   pre-reset heading. At the intended near-0-degree loader pose, only X changes.
5. Only RIGHT P17 is sampled by these route calls, for three readings. FRONT,
   BACK P18 and LEFT are not consulted, and BACK cannot contribute a rejection.
6. With the default flag, modeled Toggle/loader/goal intersections still reject
   a reading. The verified-clear flag bypasses only those modeled obstruction
   gates while range, returned confidence, incidence, wall consistency,
   off-field and per-axis 6-inch gates remain active.
7. RESULTS keeps eight motion rows and gives reset history independent `<` and
   `>` browsing. New entries follow automatically until browsing backward;
   returning to the newest entry restores following.
8. The reset record shows resulting route-frame X/Y and only the delta actually
   applied. Rejected axes retain their old coordinate with zero delta; complete,
   partial, unchanged and skipped resets use the matching outcome label and
   compact sensor reasons.
9. History survives disable, clears on the next run, retains at most 64 entries
   and visibly reports producer losses or evicted old entries. Its record must
   use the reset's existing median report without extra sensor reads.

Hardware acceptance is pending. After resets are deliberately re-enabled,
capture the `WALL RESET`
line for RIGHT P17, its implied route-frame coordinate, the accepted-axis count
and before/after pose. Confirm BACK P18 is absent. Measure the physical
tracking-center position independently and repeat unchanged trials to validate
mount/range accuracy and repeatability. At the intended near-0-degree heading,
verify that X is corrected while Y and heading are retained. Keep the verified
right beam bare; if that assumption cannot be guaranteed, do not use the
exception. Verify disable stopping during the settle/read window. Do not treat
a successful build, host test, operator line-of-sight check or single field
reading as physical validation.

## Credits

The reset reuses the repository's existing team wall-localizer and customized
LemLib pose framework. Retain the root MIT `LICENSE`, Liam Teale/LemLib
contributor credit and existing source comments. Students must understand and
validate the sensor geometry and route decision before competition use.
