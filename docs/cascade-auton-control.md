# Cascade commands in autonomous

The P6 encoder-to-height calibration still estimates height above the floor.
The PID controls upward motion; it does not estimate height.

```cpp
auto& cascade = superstructure.cascade();
cascade.moveToHeight(18);          // Upward PID, nonblocking.
cascade.waitForHeight();          // Wait for completion when required.

cascade.returnToBottom();        // Nonblocking; can overlap with drive.
```

For scoring on the way down:

```cpp
superstructure.startLowerToBottom(2500, {.openClawBelowIn = 18});
// The next drive or mechanism step can start immediately.
```

This queues one bottom-switch return and arms one motorized-claw open
below the specified height (inches above the floor, strictly above the
6-inch bottom reference). It does not wait for the claw or lift. The
descent continues to H and seats as usual; both voltage phases are capped
at 7 V unless overridden. A timeout, fault, disable, already-seated lift,
or a newer lift/claw command before release prevents a late opening.
Plain returns and driver inputs do not arm this feature.

- The raise uses P = 2500 mV/in, I = 0, D = 120
  mV per in/s, a 0.35-inch tolerance, and the existing per-move voltage
  options. It never commands down. If asked to go to a height below the lift
  and outside tolerance, it stops and reports `TARGET BELOW LIFT`.
- Bottom return uses the same switch controller as B: 11 V down until H is
  pressed, then 8 V down for 200 ms and HOLD. If already seated, it skips all
  powered motion. The default timeout is 5 s, and sensor faults stop the
  request. It does not command the claw.
- Use `lowerToHeight()` for an intermediate descent. The `returnToBottom8V()`,
  `returnToBottom6V()`, and `returnToBottom4V()` variants cap both phases of
  that one bottom return. Other moves keep their configured limits.
