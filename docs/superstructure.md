# Superstructure

`Superstructure` owns the robot's three mechanisms: `Claw`, `Cascade`, and
`ActiveToggle`. The drivetrain is separate.

| Mechanism | Hardware | What owns motor writes |
| --- | --- | --- |
| Claw | P3 motor, P2 jaw rotation | The claw service in the persistent output task |
| Cascade | P4, P19, P20 motors; P6 position; H bottom switch | The cascade's 10 ms sampler |
| Active toggle | P7 optical sensor, shared P20 motor | The cascade sampler, which arbitrates P20 |

Autonomous routines request actions through the owning subsystem:

```cpp
auto& cascade = superstructure.cascade();
auto& claw = superstructure.claw();

cascade.moveToHeight(18);
claw.close({.liftAssist = false}); // Use an explicit route lift target.
cascade.waitForHeight();
claw.open();

auto result = superstructure.activeToggle().alignToAlliance(1500);
```

Driver claw input is published even while drivetrain handoff is unavailable.
The superstructure coordinates the current-trip carry assist and routes a
driver B bottom-contact event to the claw's matchload position. The sampler
and output task retain their existing mode and cancellation checks.

See [claw commands](claw-auton.md) and
[cascade commands](cascade-auton-control.md). Historic pneumatic replays
are supported by host-only simulator types; there is no pneumatic claw or
toggle subsystem in the firmware.
