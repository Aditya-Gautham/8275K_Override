# Pneumatic toggles — shared valve G

`TogglePistons` owns one Brain three-wire G valve commanding both pistons together.
The intended UP state pressurizes/retracts them; DOWN vents the circuit so bands
lower the toggles. The separate claw remains on H. No route or selector changes
are part of this addition.

The operator reported the initial polarity was reversed. The corrected default
is `upValue=true`: valve output true commands UP and false commands DOWN.
Setting `upValue=false` inverts that mapping. Recheck startup, R2 and autonomous
deployment physically after downloading the correction;
software labels do not establish pressure, piston travel or arrival.

## API and controls

The global instance is `togglePistons`; its interface is in
`include/subsystems/toggle_pistons.hpp`:

- `initialize()` commands UP once per program run; repeated calls retain state.
- `raise()`, `deploy()` and `toggle()` request UP, DOWN or the opposite command.
- `position()` returns the last commanded enum, not measured piston position or
  confirmation that the valve write succeeded. Both pistons share that command.
- `beginDriverControl(r2Held)` consumes a held R2 without changing position.
  `updateDriverInput(enabled, r2Held)` toggles on a fresh enabled rising edge.

| Event | Command behavior |
| --- | --- |
| Construction/program startup | UP, before IMU calibration |
| `competition_initialize()` | Explicitly UP for pre-match setup |
| Enabled project-autonomous entry | DOWN before the selected route |
| Enabled driver R2 press | Toggle the retained command once |
| Driver entry or `disabled()` | Retain the last command |

R2 must be released and pressed again after being held at driver entry; holding
it does not repeat. It is independent of R1 cascade return, B claw toggling and
L1/L2 manual lift controls while the enabled driver loop is running. Its first
press may raise or lower, depending on the retained command.

The existing SELECT-tab test RUN also enters `autonomous()`. Deployment occurs
before route dispatch, including selection of None or a route later rejected by
its motion checks. There is no pneumatic settling delay or deployment-feedback
gate before driving. Direct API commands do not enforce mode checks internally;
the current callback/button wiring supplies them. Pre-match UP is an explicit
command, not a promise that all disabled-mode activity retains the previous state.

## Physical acceptance still required

Host valve fakes and callback checks are not hardware validation. With the
mechanism clear and handled under the team's pneumatic safety procedure:

- Verify G, both pistons' shared plumbing, and physical UP/DOWN for both values.
  Confirm band-driven lowering and pressurized retraction without interference.
- Check startup/restart, pre-match UP, autonomous/test-RUN DOWN and sufficient
  deployment time before the route encounters an obstacle.
- Check R2 press/hold/release, held entry, repeated transitions and simultaneous
  R1/B/L1/L2 inputs; G operation must not change claw H or lift commands.
- Verify disable/driver-entry retention and behavior with inadequate air pressure
  or lost power. Retaining a valve command does not remove stored pneumatic or
  band energy and is not a guaranteed mechanical safe state.

No pressure sensor, end-position feedback, independent piston control or physical
success result is added. Record physical observations before accepting the setup.
