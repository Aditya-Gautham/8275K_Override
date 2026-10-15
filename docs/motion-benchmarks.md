# Forward translation benchmarks and angular testing

Recorded 2026-10-13. The operator accepted forward translation tuning for now
after the 48-inch test and requested angular testing next. Translation settings
remain unchanged. Physical errors below are operator estimates, not exact
measurements derived from odometry.

## Forward test results

| Test | Exit bands in inches | Operator observation | Received motion outcome |
|---|---|---|---|
| Forward 24 before refinement | Small 1, large 3 | A little less than one inch short | LARGE_SETTLE, 1.153 s; end X -0.038 in, Y 23.098 in, heading -0.461 degrees; position error 0.903 in |
| Forward 24 after refinement | Small 0.5, large 0.75 | Slightly closer; modest improvement | LARGE_SETTLE, 1.531 s; end X -0.123 in, Y 23.489 in, heading +0.087 degrees; position error 0.526 in |
| Forward 48 after refinement | Small 0.5, large 0.75 | Less than half an inch of error; sign not specified | Manual test with CSV disabled; elapsed time, heading error, drift and exit branch were not supplied |

The two 24-inch rows use received final-outcome records from
`logs/motion-tests/0-22481a-run-0001/records.json` and
`logs/motion-tests/0-232300-run-0001/records.json`. Their full captures are
incomplete, so they do not establish complete velocity curves, overshoot or
oscillation statistics. The 48-inch observation comes directly from the
operator's report in this lab session.

## Retained translation configuration

Default selector 0 uses P 4.1, I 0, D 4, windup range 0, slew 15 output units
per iteration. Small settle requires error below 0.5 inches for 100 ms; large
settle requires error below 0.75 inches for 300 ms. Point heading correction
uses P 1, I 0, D 30. Commands use PROS -127 to 127 units, not volts; PID follows
the installed LemLib per-iteration convention.

Both tests seed odometry at (0,0,0), heading zero forward, with a 5-second
timeout and maximum command 127. Current odometry uses 2-inch tracking wheels,
vertical offset 0 inches and horizontal offset -2.125 inches, with P5 reversed
and P6 forward. IMU P2 has scale 1. These observations support the operator's
current forward-motion decision, not repeatability across loads or surfaces.
Reverse testing is deferred by request.

## Angular benchmark

The operator reported the 90-degree clockwise turn was perfect to the naked eye,
with no visible endpoint error. This is visual acceptance of that trial, not a
measured zero-degree error. Elapsed time, exit branch and oscillation count were
not supplied; CSV was disabled.

The exact angular configuration used was selector 0: P 1.09, I 0, D 4,
windup range 5 degrees, slew 20 output units per iteration, small settle
1 degree for 100 ms and large settle 3 degrees for 200 ms. The test used seed
(0,0,0), target heading 90 degrees, explicit clockwise direction, maximum command
127, no configured early exit, and a 5-second timeout.

## Larger turn with the default PID

At 180 degrees with selector 0, the operator reported approximately 5 degrees
of overshoot and confirmed the robot stopped there rather than returning.
This is a physical estimate; an IMU endpoint, exit reason and elapsed time were
not supplied. No gains or exit settings were changed after this trial.

## 180 degree benchmark with the alternate PID

The benchmark trial used one clockwise 180-degree turn from seed
(0,0,0), explicitly selecting the existing angular180 preset (selector 3), as
requested by the operator. It uses P 1.59, I 0, D 11, windup range 0, slew 20,
small settle 2 degrees for 200 ms and large settle 4 degrees for 250 ms.
Maximum command 127 and the 5-second timeout are unchanged. Only the 180-degree
test's selector changed; the 90-degree benchmark, routine and selector 0 values
remain unchanged.

The operator reported this selector-3 trial was much better, with very slight
overshoot visually estimated at approximately 1 degree. This is an approximate
physical observation, not an exact IMU endpoint or a repeatability statistic.
Elapsed time, exit branch and oscillation count were not supplied; CSV stayed
disabled. Compared with the earlier selector-0 trial's approximately 5-degree
final overshoot, this trial supports retaining the existing 180-degree preset
without further gain changes for now. It does not change the 90-degree benchmark.

There is no commanded translation, return, repetition or mechanism actuation.
Physical drift during a turn remains possible. CSV stays disabled; Brain
RESULTS remains available. Only enabled autonomous can start the test, not
startup or driver control. Forward 48 and Turn 90 CW remain separate selections.
Record final angle, short/overshoot direction, visible oscillation, and Brain
exit reason/time if accessible.

## 135 degree benchmark

The operator reported the clockwise 135-degree trial was "good." It used
selector 2 (angular135), P 1.69, I 0, D 11, windup range 0, slew 20,
small settle 2 degrees/200 ms and large settle 4 degrees/250 ms. The routine
seeded (0,0,0), explicitly commanded clockwise heading 135 degrees, with maximum
command 127 and a 5-second timeout. CSV was off. No numerical angle error,
elapsed time, exit branch or oscillation count was supplied; "good" is preserved
as the operator's qualitative result rather than interpreted as zero error.

## Pending 45 degree test

The new default is a single clockwise 45-degree turn using the existing
short-turn preset, selector 1, P 2.07, I 0, D 11. The code labels this preset
"short" but does not specify or automatically enforce a less-than-90-degree
range; this trial will establish evidence for 45 degrees only.

It uses windup range 0, slew 20, small settle 2 degrees/200 ms, large settle
4 degrees/250 ms, maximum command 127 and a 5-second timeout. It seeds
(0,0,0), commands only one turn, and ends before another test can begin. The
45-degree routine is not automatically chained after 135. CSV remains off,
enabled autonomous is required, and existing benchmark settings are unchanged.
The 45-degree test has no physical result yet. Turn 135 CW remains selectable.
