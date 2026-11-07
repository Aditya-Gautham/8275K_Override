# Prog Skills motion chaining

## Current state: center-goal/toggle section only

Chaining remains disabled before `// MOTION CHAIN STARTING FROM HERE:` in
Prog Skills. After that comment, the first seven chassis motions opt in to
outgoing handoffs. The final reverse move to `(8, 48)` remains unarmed, so it
acknowledges zero output before the lift-lowering request, scoring delay and
claw release. Other autons are unchanged.

All existing motion parameters, coordinates, mechanism calls and delays are
preserved. Short nonblocking cascade requests between motions share the
existing 50 ms handoff budget. No additional wait or settling delay was added.
Turns retain their zero default early-exit range: they carry through on an
actual target crossing; ordinary settled exits still stop. The toggle approach
is armed to carry into the reverse departure on EarlyExit within the 50 ms
handoff budget; otherwise the normal stop path applies. Verify contact, clearance and direction reversal
physically. Compilation is not evidence of safe or accurate hardware motion.

## Previous implementation (historical)

Only `progSkills()` opts in. Existing LemLib credits and the team's modified
Point/Turn controllers are retained. The chaining patch adds markers to the
student-edited route without retuning its PID gains or changing its targets.
The current route with powered handoffs is not physically validated.

`motiontest::chainNextMotion()` immediately before a Point/Turn call marks that
motion's **outgoing** transition. On LemLib's `EarlyExit` with nonzero `minSpeed`,
the runner keeps the last commanded output until the next controller publishes
its command. Calls remain synchronous: this is not asynchronous motion execution.
The one-shot marker is consumed even if the motion is skipped or rejected.
Retention is restricted to direct-script jobs; `runSequence()` always stops
between its test steps, even if a request's public `chainToNext` field is set.

The 1+5 route contains an opener followed by five explicit pickup/scoring cycles.
Its eight current opt-in markers cover:

- Opening loader approach -> docking turn.
- Docking turn -> reverse pickup approach, in the opener and all five cycles.
- Opening goal-facing turn -> reverse scoring approach.

Departures from the loader and the later goal turns are not marked for chaining.
The first transition contains the existing nonblocking cascade
stop/start requests before the next drivetrain controller. Those calls only
publish lift requests; the drivetrain deliberately retains its command through
that brief work. They share the same 50 ms handoff budget, not an extra allowance.

The pickup and scoring endpoints are unmarked and acknowledge zero output
before their mechanism actions/waits. Their existing early-exit distances still
apply: a stopped endpoint does not promise exact physical arrival or no coasting.
The goal-facing turn retains its existing zero-degree early-exit range; chaining
there requires crossing the target angle. A normal settle still stops.

All other autons and test sequences default to the existing stop-between-calls
behavior. Timeout, settle, cancellation, fault, invalid request and route end
stop as before. Disable, driver ownership, sensor health and run-generation
checks remain in the sole drivetrain writer. An unconsumed outgoing command
expires after **50 ms**, checked by the 5 ms output task. Thus a delayed script,
including slow logging, stops instead of holding a previous command indefinitely.
This deadline is a safety bound, not a guarantee that every transition chains.

Host checks cover the exit-policy matrix, one-shot source integration, real
Point/Turn early exits and subsequent commands, timeout/fault/cancellation,
handoff expiry and timestamp wraparound. Compilation/host tests do not establish
clearance, physical stopping distance or trajectory accuracy. Check the changed
approach transitions with a clear area and verify disable stopping on hardware.

Lift request sequencing and fixed scoring delays are not altered by the chaining patch;
this does not resolve the separately reviewed cascade timing concerns.
