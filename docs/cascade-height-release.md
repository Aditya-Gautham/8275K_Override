# Scoring descent with height-triggered claw release

This is a historical routine. The pneumatic height-release API below is no
longer in the robot firmware. See [Cascade commands in autonomous](cascade-auton-control.md)
for the rebuilt robot.

## Change and rationale

The earlier opt-in bottom-return helper copied driver R1's fixed 12 V descent.
That could command full voltage when releasing a score well above the bottom:
its PID transition is measured from the bottom, not from the release height.
The operator initially requested 8 V for scoring, then reduced that request to
7 V and now 6 V. This is a voltage change, not a new trajectory or a claim that
these settings have been physically validated.

`scoringLowerConfig` copies the existing return profile and changes only its
fixed descent voltage to 6 V. Driver R1 remains unchanged at 12 V. Both profiles
switch to the existing quick PID within 5 inches of the calibrated bottom. The
quick PID retains its 2 V minimum for target-directed output, 12 V maximum and
existing gains. It is not a constant 2 V phase; opposing damping is not boosted
to the minimum. No motor directions, calibration, or ordinary autonomous height
move voltages are changed.

## Calls and units

```cpp
if (cascade_bringup::startLowerToBottom(10000, {.openClawBelowIn = 26.5})) {
    cascade_bringup::waitForClawRelease();
}
// Drive can continue while the lift finishes its bottom return.
```

The timeout is milliseconds. The release height is estimated inches above the
floor, not extension. The helper is nonblocking; the optional wait concerns the
claw release, not arrival at bottom. A threshold strictly below the measured
height has not yet triggered; the claw opens only when valid height is strictly
less than the threshold. Starting below the threshold may release immediately.

The target remains the calibrated 3.8-inch bottom with a 0.5-inch stop tolerance.
Thresholds must be above bottom plus tolerance (currently 4.3 inches), otherwise
the controller could stop before triggering release. Invalid requests do not
replace an existing valid request. Starting below bottom does not command a
raise. The descent uses COAST and restores the preceding brake mode on exit.

## Ownership and continuation

Each release belongs only to its own accepted cascade request. It fires at most
once, and does not reopen the claw during a later pass through that height.
Explicit claw commands, driver takeover, disable, cancellation, replacement,
timeout and invalid lift feedback retire a pending release. B is not gated by
height, and no other autonomous routine gets a global claw interlock.

The release wait must not return success while an open is merely queued and
can still be cancelled by the immediately following lift command. Success
indicates that the output writer processed the valve command, not that the
piston finished moving or that a pin has physically cleared the claw.

Prog Skills scoring blocks opt in explicitly. Matchloader pickup moves,
non-scoring height changes, drive targets/timeouts and other autonomous routines
retain their existing behavior. Release waiting replaces the corresponding
fixed scoring delay and unconditional claw-open call. A later explicit lift
request can replace the remaining bottom return; it is not silently ignored.

The seven release heights, in route order, are 26.5, 4.5, 10, 15.5, 22, 28.5,
and 4.5 inches. The operator approved 4.5 inches in place of the old 3- and
4-inch low scoring targets because both were below the reachable release band.
The other five heights are unchanged. Cycle 1 retains its explicit raise to
11 inches after release for the cup-knock action; that new command supersedes
any unfinished bottom return. The final score waits for bottom completion too,
so normal end-of-route cleanup does not cut its descent short.

## Validation

Host tests should cover the 6 V phase, transition into the unchanged quick PID,
strict threshold comparison, one-shot release, continuation toward bottom,
queued-release cancellation, output acknowledgement, immediate replacement,
driver B, disable, timeout, sensor faults, and unchanged ordinary voltage moves.
Simulator height travel is illustrative, not measured dynamics or a stopping
distance prediction. Software results do not establish physical safety.

Software checks for the initial 8 V implementation: the PROS build passed; all 29
full-adapter scenarios passed, along with targeted driver/claw, voltage-limit,
PID, brake-restoration, motion and route checks. The simulator's 3 release,
13 existing host and 5 async-host tests passed. A complete ideal-height Prog
Skills playback issued all seven release commands without simulation errors.
Documentation review also checked the valve-write acknowledgment ordering.
The unrelated existing selector-capacity regression still fails because the
current worktree has 16 routines but the selector exposes 15 slots; that was
present before this change and has not been modified here.

For the earlier 7 V adjustment, the PROS build, all 29 full-adapter scenarios, the
two-stage controller test and all 3 simulator release tests passed. Documentation
review confirmed that driver R1 and the quick PID settings remain unchanged.

The current 6 V request changes only the scoring descent's fixed-voltage phase.
The near-bottom quick PID, height-triggered claw release, and driver R1 behavior
remain unchanged. The earlier results above are historical evidence, not
physical validation of the 6 V setting.

Physical acceptance remains pending: verify release height with a ruler and a
representative load, confirm that the pin stays seated during descent, observe
bottom impact, and verify cancellation/disable and manual B operation. Stored
air pressure and pneumatic travel remain after an electrical command changes.
