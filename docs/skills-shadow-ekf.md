> RETIRED FROM ACTIVE FIRMWARE. The shadow task and EKF controller report are
> removed from the build. All Skills sources are offline references only.
> The controller now shows raw LemLib odometry. The remainder describes the
> former experiment, not the current deployment or instructions to enable it.

# Skills EKF foundation — shadow only

## Scope and ownership

This implementation provides an independent estimator and controller-LCD
diagnostics. It does not replace production odometry, wall resets, PID tuning,
driver control, autonomous selection, cascade control, or the manual claw.
No EKF mode feeds the motion controllers yet. No simulator is required or added.

The pure `skills_localization::Ekf` owns only a pose and a 3x3 covariance matrix.
`skills_localization::shadow` owns one read-only 10 ms PROS task and publishes snapshots under
a mutex. The existing UI is the sole controller-LCD writer. Neither EKF file
commands motors or writes LemLib's pose. The build allowlist includes only these
two new Skills source files, not historical experimental mechanisms/localizers.

## Actual inputs and frames

- P6 vertical and P5 horizontal **tracking-pod rotation encoders**, not motor
  encoders. Read continuous centidegrees and convert using the configured wheel
  diameter. No EKF hardware reset/tare occurs.
- P2 IMU continuous rotation, multiplied by the existing scale. Its change is
  used once in prediction; there is no independent second absolute-IMU update.
- Configured range sensors, once wall geometry is marked validated. All four
  slots currently have port zero, so there are presently no wall corrections.

Field coordinates are inches, origin field center, +X right, +Y forward;
heading is clockwise from +Y. The pure class uses **radians** internally.
The controller reports degrees, wrapped to approximately -180..180.

`podMotion()` reproduces this repository's LemLib chord/offset equations:

```
scale = 2*sin(turn/2)/turn             (stable limit 1 at zero)
forward = scale * (vertical_delta + vertical_offset * turn)
right   = -scale * (horizontal_delta + horizontal_offset * turn)
```

The minus sign matters: the vendored LemLib uses left-positive local horizontal
movement. The new class declares right-positive movement. Do not copy offsets
from an older robot or change this convention based only on their sign.

The adapter samples the same devices independently of LemLib; it is not yet a
shared single-sample odometry hook. Readings can differ slightly in timestamp.
The pure helper enables testing while leaving all vendored motion/odometry code
unchanged. A common timestamped input stream is a later integration improvement.

## Prediction and uncertainty

The state is `[x, y, heading]`. Apply center-corrected forward/right movement at
the interval's midpoint heading. Propagate covariance with
`P_next = F * P * F^T + G * U * G^T`.
`F` describes sensitivity to previous pose; `G` describes sensitivity to motion
increments; `U` contains provisional increment variances.

Initial position sigma is 0.5 inch and heading sigma is 1 degree. Variance grows
with forward/sideways travel and rotation, plus a small assumed IMU time-drift
term. These coefficients are **assumptions, not collected measurements**.
The first model treats increment errors as independent; it does not explicitly
model pod-offset uncertainty correlated with IMU error, slip biases, or wheel
eccentricity. Characterization and replay should inform later refinements.

Zero measured movement changes no mean position/heading. Covariance can still
grow from assumed IMU drift, and a genuine range correction can change the mean
while stationary. There is no particle noise or resampling.

## Range correction

At most every 50 ms, the adapter uses the existing wall-localizer validity,
confidence, incidence and obstruction checks, with an additional adapter check
rejecting missing devices or failed confidence reads. It passes the original measured
range and assumed sigma—not its converted X/Y—to `correctRange()`.
There are no catch-up correction reads. This is a provisional 20 Hz maximum,
not proof of sensor-frame freshness; device characterization may require a
slower rate or explicit fresh-frame handling.

The EKF predicts the distance from the transformed sensor lens to the nearest
rectangular wall. The measurement Jacobian includes mounting offsets and heading.
This allows range information to affect heading when geometry makes it observable;
a single wall reading does not independently determine the complete pose.
Near wall-selection corners and outside-field sensor origins are rejected.
The nonlinear model is locally linearized: this is known-start localization,
not global recovery or reliable kidnapped-robot detection.

An innovation gate rejects disagreement beyond three predicted standard
deviations. The Joseph covariance update reduces numerical asymmetry/negative
variance issues. Invalid data/outliers do not become zero-distance observations.
Rejected short readings are not guaranteed to cover every robot/game-object
obstruction: field models and physical obstruction tests remain necessary.

Existing field bounds, sensor mounts, obstruction models and noise sigma values
are inherited team configuration, not newly measured facts. The wall-validation
flag must stay false until the actual setup has been checked.

## Startup, resets and faults

Until raw tracking has healthy configured inputs, show `EKF WAIT ODOM`.
The current calibration-only switch permits provisional tracking using supplied
offsets (-0.25 in vertical, -2.25 in horizontal), while the geometry-validated
flag stays false and general navigation remains blocked. Once ready, seed from
LemLib pose once and then predict from pod/IMU increments. The five-turn test
explicitly resets both estimates into its local zero frame.

Sensor loss, a sampling gap over 100 ms, implausible movement (over 200 in/s or
20 rad/s), or numerical failure latches a shadow fault. These conservative jump
checks affect only EKF diagnostics, never manual controls. The last estimate is
stale, not live. Recovery requires a restart or explicit `shadow::reset()` at a
known pose; missing movement is never silently discarded and declared healthy.

`shadow::reset(Pose)` resets only the estimator and software sample references.
It does **not** reset LemLib or sensors. External `chassis.setPose()` calls are
not automatically synchronized to the shadow estimator yet. Call the shadow
reset explicitly when introducing a new known-start frame. Route/reset and
motion-controller integration are deferred; do not compare poses in mismatched
frames or interpret raw/filtered divergence as absolute ground-truth error.

## Controller screen

- Row 1: existing cascade floor height.
- Row 2: existing continuous startup-relative cascade angle.
- Row 3: `EKF WAIT ODOM`, `EKF FAULT/STALE`, or alternating EKF X/Y and heading
  every three seconds. `E` labels the EKF estimate; `A` is cumulative accepted
  range corrections since reset (zero means prediction-only).

The controller has only three rows; cascade reference health remains available
on the Brain's cascade panel instead of the previous third controller row.
The UI updates one row per 100 ms tick (each row about every 300 ms). This is
not the estimator's update rate. A snapshot older than 100 ms is displayed as
stale. Coordinates are estimates, not a claim that calibration has passed.

## Verification and next evidence

Run `python3 -m unittest discover -s tests -p 'test_*.py'` after `make`.
Host tests cover field-frame motion, angle wrapping, pure-rotation offset
compensation, all walls and sensor offsets, numerical Jacobian checks,
outlier/invalid rejection, stationary mean stability, covariance symmetry/PSD,
and repeated updates. Source/build checks verify no EKF motor/pose writes and
unchanged team LemLib/PID sources. They do not establish live scheduling margin,
sensor latency, measured noise, or physical accuracy.

Before physical acceptance: enter measured pod geometry, confirm signs and IMU
behavior, validate raw odometry, configure/characterize range sensors, and log
shadow estimates against surveyed positions. Verify stale/fault behavior through
sensor disconnection and deliberate encoder resets. Do not enable EKF motion
control until physical evidence supports it.

Student evidence prompts: explain the state and each input; record measured
sensor uncertainty separately from assumptions; identify when corrections were
accepted/rejected; compare estimates against independently measured truth;
justify any change to noise or rejection settings. No physical trials, student
reasoning, or accuracy results are fabricated by these tests.

## Sources and credits

- Existing vendored LemLib odometry (`src/lemlib/chassis/odom.cpp`) supplies the
  chord/offset convention; retain the root `LICENSE` (Liam Teale and LemLib
  contributors, MIT) and existing credits.
- The team's `robot/wall_localizer` supplies sensor/field validity checks.
- Welch and Bishop, *An Introduction to the Kalman Filter*, for EKF/Jacobian
  and covariance concepts: https://www.cs.unc.edu/~welch/media/pdf/kalman_intro.pdf
- ROS robot_localization sensor-configuration guidance, particularly duplicate
  information: https://github.com/cra-ros-pkg/robot_localization/blob/rolling-devel/doc/configuring_robot_localization.rst

New code and this explanation are AI-assisted scaffolding. Students must review,
understand, adapt, validate and credit retained material. This document is not a
completed student-authored judged notebook entry.
