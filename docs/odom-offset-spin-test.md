# Retired spin experiment — do not use prior launch instructions

The five-turn routine, driver/startup autorun, Brain touch RUN task and spin
recorder have been removed from active source. The user reported an injury
after starting driver control caused autonomous rotation. Autonomous motion
must not run in driver mode.

Current firmware uses raw two-pod + IMU odometry; no EKF task is active.
The controller alternates raw X/Y and continuous heading instead of EKF.
Only the competition autonomous callback may dispatch a route, with a second
autonomous/enabled check at dispatch. The later, operator-requested Forward 24
translation test is now the default; None remains available. Other legacy
routes remain blocked. No spin routine or driver launch has been restored.

The operator subsequently accepted vertical offset 0 in, horizontal offset
-2.125 in, nominal 2-inch wheels, and reversed P5 for initial translation
testing. The failed spin results do not establish motion PID accuracy or IMU
scale. See README for the current persistent-worker test and handoff safeguards.

Do not run old binaries or follow the superseded autorun procedure.
Rebuilding does not replace the program on the Brain. No download or physical
safety validation is performed automatically.
