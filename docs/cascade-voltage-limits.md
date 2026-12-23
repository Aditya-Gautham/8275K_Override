# Per-move cascade voltage limits

`robot::subsystems::HeightMoveOptions` sets voltage limits for an upward PID
move. These are voltage magnitudes, not physical speed limits. The
switch-based bottom return uses its own voltages.

## API and units

Inside the existing enabled-autonomous flow, start a nonblocking request:

```cpp
const robot::subsystems::HeightMoveOptions limits{
    .minVoltage = 2, .maxVoltage = 6
};
const bool accepted = superstructure.cascade().moveToHeight(12, 1500, limits);
```

Height is estimated inches above the floor, timeout is milliseconds, and the named
limits are **volts**. `accepted` means request publication, not arrival; the existing
sampler owns outputs and checks feedback. `waitForHeight()` can wait for that request.
Its return value reports completion rather than request acceptance. Only wait
if the start call succeeded and the next step needs the lift in position.

Defaults are `minVoltage=0`, `maxVoltage=12`. Omit options or explicitly pass
`HeightMoveOptions{}`.

## What the limits do

The PID calculates an upward command and caps it at the maximum. The
minimum only boosts a positive command; it does not force motion when the
controller commands zero. A 10 V ceiling alone does not command 10 V.

Options must be finite and satisfy `0 <= minVoltage <= maxVoltage <= 12`.
They are validated in volts, then independently rounded to the nearest millivolt
using `lround(volts * 1000)`; tiny positive values can round to zero. The sampler
copies those integer limits into the accepted request's configuration. Invalid
parameters or disabled autonomous mode reject the request. A valid accepted
request replaces the previous one. Defaults apply again to a later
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
