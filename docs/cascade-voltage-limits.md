# Per-move cascade voltage limits

`cascade_bringup::HeightMoveOptions` adds autonomous lift-command limits without
changing routes, calibration, target tolerance, timeout policy or the R1 PID/COAST
return. These are voltage magnitudes, not physical-speed limits or a motion profile.

## API and units

Inside the existing enabled-autonomous flow, start a nonblocking request:

```cpp
const cascade_bringup::HeightMoveOptions limits{
    .minVoltage = 2, .maxVoltage = 6
};
const bool accepted = cascade_bringup::startMoveToHeight(12, 1500, limits);
```

Height is estimated inches above the floor, timeout is milliseconds, and the named
limits are **volts**. `accepted` means request publication, not arrival; the existing
sampler owns outputs and checks feedback. `waitForHeight()` can wait for that request.
As a blocking alternative, use
`cascade_bringup::moveToHeight(12, 1500, limits)`, which starts and waits; do not
start the nonblocking example first and then submit this alternative concurrently.
Its return value reports completion rather than merely request acceptance.

Defaults are `minVoltage=0`, `maxVoltage=12`. Omit options or explicitly pass
`HeightMoveOptions{}`; avoid an untyped empty `{}` with the overloaded start API.
The legacy third **integer** argument remains a raising command in **millivolts**:
`startMoveToHeight(12, 1500, 6000)` requests 6000 mV while raising, not a 6 V
bidirectional limit. Zero retains the configured raise default. The existing
`startRaiseFullSpeed(...)` helper uses that legacy 12000-mV raising override;
lowering still uses its configured command. Choose the named-options overload for
per-request limits in both directions; it does not also override the base raise command.

## What the limits do

The unchanged autonomous base commands are 8400 mV raising and 1800 mV lowering.
After choosing direction and the existing controller's movement magnitude, the
controller clamps that magnitude to the accepted minimum/maximum. Thus 2–6 V
limits produce 6 V raising and 2 V lowering while movement is requested. A 10 V
maximum alone does not make the default raise command 10 V. There is no added
acceleration ramp, distance-dependent braking or PID tuning.

Options must be finite and satisfy `0 <= minVoltage <= maxVoltage <= 12`.
They are validated in volts, then independently rounded to the nearest millivolt
using `lround(volts * 1000)`; tiny positive values can round to zero. The sampler
copies those integer limits into the accepted request's configuration. Invalid
parameters, disabled autonomous mode or a pending/running request reject the new
request without replacing the existing one. Defaults apply again to a later
default request; these limits are not a global speed setting. A START REJECTED
diagnostic describes the new attempt; it does not cancel an earlier accepted move.

Tolerance entry, target crossing, timeout, cancellation and feedback faults take
precedence over clamping: their motion command remains zero even with a nonzero
minimum. A zero maximum is allowed but supplies no movement voltage, so an
out-of-tolerance request can remain active until timeout. It is not a disable or
an emergency stop: existing HOLD braking may still apply torque at zero command.

## Validation still needed

Host checks cannot establish actual voltage under load, speed, stopping distance,
holding or physical endpoint accuracy. Before accepting new limits, measure safe
up/down trials with representative loads; check stall, overshoot, bottom impact,
timeout, disable/manual takeover and subsequent default-request behavior. Higher
minimum voltage can increase impact or overshoot; a low maximum can prevent reaching
the target. Neither the voltage bounds nor an estimated tolerance pass guarantees
mechanical clearance or an impact-free stop. No hardware trial is claimed here.
