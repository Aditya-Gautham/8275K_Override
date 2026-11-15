> **Current setup flow:** two sensor-only setup programs, one per setup spot:
> slot 8 (`tools/auton_setup_recorder`, Enoch's reference and the Elims start
> pose) and slot 1, "JIA_setup" (`tools/auton_setup_recorder_awp`, our reference and the
> Solo AWP start pose). `DRIVER_SETUP_ALIGNMENT` below therefore defaults to
> **false** so the match program always drives; the rest of this page describes
> the in-program ALIGN tab for when that flag is turned on to debug it.

# R5 alignment in the normal driver program

The `codex/auton-setup-aligner` branch has been merged locally. Its standalone
slot-8 sensor tool is preserved. The normal root PROS build now reuses that
branch's `Aligner`, targets and tolerances without running a second odometry
task or initializing another set of sensors. LemLib/team source credits remain.

`DRIVER_SETUP_ALIGNMENT = true` in `include/robot/competition.hpp` opens ALIGN
when normal driver control begins. Both joystick axes command zero; the sole
drivetrain output owner independently enforces zero in driver mode. Motors stay
in coast for manual placement. Screen RUN and the old SELECT/ZERO are blocked.
No new callback starts an autonomous routine. **Existing cascade/claw/toggle
buttons and startup pneumatics remain active; this is not a mechanism lockout.**
Disabled/mode changes retain their existing stopping behavior.

1. Place the tracking center at **(-6.25, -16, 180 degrees)** in the same route
   coordinate frame used by the setup recording, with the robot stationary.
2. Start the normal program and enter driver control. Existing IMU calibration
   still runs. The first healthy driver tick **force-seeds** that assumed
   reference once; it does not independently measure the starting coordinates.
3. Push/turn the robot by hand. ALIGN shows current/target/error for X, Y,
   heading and front distance. Targets are **(-6.55, -14, 139.32 degrees)**,
   **front 158 mm**. There is no extra -48-inch frame conversion.
4. All checks must be within **0.5 inch, 1 degree and 10 mm** for **500 ms**.
   Green means the configured comparisons passed, not independent physical
   accuracy. Leaving tolerance removes green. Only FRONT is required; back,
   left and right readings cannot block alignment. Unavailable readings show
   `--`, not false zeroes. IMU and both tracking pods must be healthy.

Driver re-entry does not re-zero the pose, but resets the 500 ms stable window
so disabled time cannot count toward a pass. Tracking loss observed by a driver
tick after referencing invalidates alignment until restarting at the reference.
This adapter does not monitor tracking health while outside driver control;
restart at the reference if sensors were unplugged/reset during that interval.
A missing front sensor
only prevents its check passing and can recover without restarting. Restart at
the reference after any autonomous run or other manual pose reset; do not treat
arbitrary `setPose` coordinates as the original setup reference.

This mode does not change the selected autonomous routine (**Elims Opener**) or
any route. **Field-enabled autonomous still executes the selected route.** The
display is not an interlock against field autonomous. Set
`DRIVER_SETUP_ALIGNMENT = false` and rebuild before normal competition driver
use; that restores the original joystick response and screen RUN/ZERO behavior.
The ALIGN tab then explicitly says alignment is disabled.

Host checks cover the original R5 evaluator, one-time referencing, tracking-loss
handling, driver-only adapter placement, read-only rendering, screen-launch
blocking and both zero-output gates. Physically verify front sensor port/label,
initial reference, directions, tolerances, green/loss of green and joystick
lockout before relying on setup. No physical validation or flashing is implied.
