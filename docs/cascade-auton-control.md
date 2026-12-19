# Cascade commands in autonomous

The P6 encoder-to-height calibration still estimates height above the floor.
The PID controls upward motion; it does not estimate height.

```cpp
cascade_bringup::moveToHeight(18);          // Upward PID, nonblocking.
cascade_bringup::waitForHeight();          // Wait for completion when required.

cascade_bringup::returnToBottom();        // Nonblocking; can overlap with drive.
```

- The raise uses the previous Y PID gains (P = 1200 mV/in, I = 0, D = 120
  mV per in/s), a 0.35-inch tolerance, and the existing per-move voltage
  options. It never commands down. If asked to go to a height below the lift
  and outside tolerance, it stops and reports `TARGET BELOW LIFT`.
- Bottom return uses the same switch controller as B: 11 V down until H is
  pressed, then 8 V down for 200 ms and HOLD. If already seated, it skips all
  powered motion. The default timeout is 5 s, and sensor faults stop the
  request. It does not command the claw.
- Existing route behavior was not changed. Convert only steps that actually
  intend to reach bottom to the new return call. Intermediate lower targets
  need their own design; don't substitute a bottom return for them.
