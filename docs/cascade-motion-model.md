# Cascade motion model (offline)

The first simulator fit uses separate ascent and descent responses because the
lift speeds up and stops differently in the two directions. It uses commanded
voltage (V), time (s), and continuous P6 shaft position (degrees). It does not
isolate gravity from other causes such as friction or backlash, and does not
change robot firmware.

## Initial 8–12 V fit (December 12, 2026)

For each direction, shaft speed approaches a fitted steady speed exponentially
while powered, with a fitted onset delay. The steady speeds at 8 and 12 V are
fit separately; the formula is linear between those voltages. After release,
the model uses an effective hold delay followed by an exponential speed decay.
Both fitted hold time constants reach the 3 ms lower bound. The 10 ms logging
interval and repeated rotation-sensor values do not resolve that behavior; use
the fit to estimate total stopping travel, not to infer a physical 3 ms brake
response.

Training uses 36 manual pulses: the 12 V IMG_1988 run and the first part of the
8 V IMG_1990 run (before 27 s). Accepted pulses start at rest, stay in the
300–1800° engaged shaft range, and have intact telemetry through approximately
250 ms after release. The shutdown drop and incomplete last pulse are excluded.
Each test pulse starts from its preceding measured encoder position, then runs
without position updates. The previous IMG_1988 ruler calibration converts
shaft displacement into inches; it is not a second ground-truth measurement.

### Initial validation

Stop RMS error against mapped P6 readings, about 250 ms after release:

| Data | Ascent | Descent |
|---|---:|---:|
| Fit data | 0.35 in (22 pulses) | 0.30 in (14 pulses) |
| Separate 12 V IMG_1989 run | 0.68 in (5) | 0.47 in (5) |
| Reserved 8 V tail of IMG_1990 (within-run test) | 0.21 in (4) | 0.41 in (4) |

The instant-speed baseline had higher error in all four held-out direction and
voltage groups. However, on one 12 V descent the lift reached about **1.52 in
farther down** than predicted before rebounding, as estimated from P6. Final
stop error alone would miss that excursion.

Against six previously annotated paused ruler frames from
IMG_1989 (five rising stops, one lowering stop), the new model had **1.18 in
RMS** error and a **1.53 in** largest miss. Using the live encoder with the
existing height map on those same frames gave **0.52 in RMS**. No IMG_1989
telemetry or ruler readings entered fitting. Video alignment was approximate:
this is a physical endpoint check, not a timed trajectory check or a
closed-loop accuracy guarantee.

### Reproduce the initial fit

From the PROS repo, with NumPy, SciPy, and Matplotlib installed:

```sh
python3 tools/cascade_characterization/fit_motion.py
```

Keep the original Scope `records.json` chunks for sessions `0-443c9`, `0-443e3`,
and `0-443f6` in `logs/cascade-tests/`, along with the geometry and ruler
observations in `outputs/cascade-img1988/analysis.json` and
`outputs/cascade-img1989/analysis.json`. The script writes
`outputs/cascade-motion-model/fit.json` and `holdout.png`.

## 6 V follow-up (December 12, 2026)

Scope session `0-443fb` added 13 training pulses before 21 s (4 ascent,
9 descent). The final seven eligible pulses, from 21 s onward, were kept
out of the fit. Steady shaft speeds are now fit at 6, 8, and 12 V, with
linear interpolation between those anchors.

Stop RMS error against mapped P6 readings, on the **same** held-out 6 V pulses:

| Direction | Old 8–12 V fit extrapolated to 6 V | Refit with 6 V data |
|---|---:|---:|
| Ascent (3 pulses) | 4.22 in | 0.28 in |
| Descent (4 pulses) | 1.44 in | 0.08 in |

The refit still underestimated the furthest travel on some pulses, by up to
**0.54 in up** and **0.62 in down** at 6 V, as estimated from P6. In the
separate 12 V test, the largest missed downward excursion was **1.61 in**.
These are peak-travel misses, not final resting errors. No 6 V ruler video
was used. On the same six paused 12 V ruler frames, the refit scored
**1.15 in RMS** (worst **1.48 in**); live encoder with the existing map still
scored **0.52 in RMS**.

To reproduce, keep the same inputs as above plus the Scope chunks for
`0-443fb` and run:

```sh
python3 tools/cascade_characterization/fit_motion.py --include-6v
```

Outputs are in `outputs/cascade-motion-model-6v/`. No more data is needed
for provisional mid-travel simulation at 6–12 V in the tested configuration.
This does not validate hard limits, slack pickup, shutdown, different loads,
rapid reversal, or lower voltages. Use live encoder feedback for positioning;
test near-target control on hardware before relying on the model there.
No production firmware was changed.
