// Host-only route fixtures. NOT part of PROS firmware.
void dockingCyclesTest() {
    chassis.setPose(58.8,0,0);
    for(int i=0;i<3;i++) {
        chassis.moveToPoint(58.8,-12.3,1500,{.forwards=false,.minSpeed=20,.earlyExitRange=1});
        chassis.setPose(58.8,-11.3,chassis.getPose().theta);
        waitAuton(200);
        chassis.moveToPoint(58.8,0,2000);
    }
}
void missedDockTest() {
    chassis.setPose(55,0,0); // Outside the assumed one-inch lateral guide.
    chassis.moveToPoint(55,-12.3,1500,{.forwards=false,.minSpeed=20,.earlyExitRange=1});
    chassis.setPose(58.8,-11.3,chassis.getPose().theta);
}
void shortDockTest() {
    chassis.setPose(58.8,0,0);
    chassis.moveToPoint(58.8,-12.3,100,{.forwards=false});
    chassis.setPose(58.8,-11.3,chassis.getPose().theta);
}
void wrongHeadingDockTest() {
    chassis.setPose(58.8,0,180); // Nose-first approach is not the rear-claw docking model.
    chassis.moveToPoint(58.8,-16,2000,{.forwards=true,.minSpeed=20,.earlyExitRange=1});
    chassis.setPose(58.8,-11.3,chassis.getPose().theta);
}
void poseResetTest() {
    chassis.setPose(0,0,0);
    waitAuton(10);
    chassis.setPose(30,40,0);
    waitAuton(10);
    chassis.moveToPoint(30,52,2000);
}
void repeatedClawCalls() {
    chassis.setPose(0,9,0);
    manualClaw.close(); // Already closed at startup: still preserve this call.
    manualClaw.close();
    manualClaw.open();
    manualClaw.open();
}
void chainingPreviewTest() {
    chassis.setPose(0,0,0);
    motiontest::chainNextMotion();
    chassis.moveToPoint(0,12,2000,{.minSpeed=20,.earlyExitRange=2});
    waitAuton(100); // Deliberate missing handoff: must stop after 50 ms.
    chassis.moveToPoint(0,24,2000,{.minSpeed=20,.earlyExitRange=2});
}
void pickupDemo() {
    chassis.setPose(0, 9, 0);
    manualClaw.open();
    waitAuton(500);
    manualClaw.close(); // Test pin at (0,0), behind robot center.
    cascade_bringup::moveToHeight(16, 3000, {.minVoltage=12, .maxVoltage=12});
    chassis.moveToPoint(0, 33, 3000, {.maxSpeed=60});
    cascade_bringup::waitForHeight();
    waitAuton(300);
    manualClaw.open(); // Drop above sandbox goal at (0,24).
    waitAuton(1000);
}
void sequenceTest() {
    chassis.setPose(0,0,0);
    cascade_bringup::moveToHeight(20,3000);
    chassis.moveToPoint(0,24,3000);
    chassis.turnToHeading(90,2000);
    chassis.moveToPoint(-24,24,3000,{.forwards=false});
    chassis.swingToHeading(0,DriveSide::LEFT,2000);
    cascade_bringup::stop();
    if (cascade_bringup::moveToHeight(5,5000,{.minVoltage=3,.maxVoltage=6})) cascade_bringup::waitForHeight();
}
void loopsAndHook() {
    chassis.setPose(0,0,0);
    manualClaw.open();
    for(int i=0;i<2;i++) {
        motiontest::whenWithin(5,[]{manualClaw.close();});
        chassis.moveToPoint(0,12,2000);
        chassis.moveToPoint(0,0,2000,{.forwards=false});
        manualClaw.open();
    }
}
void unsupportedDemo() {
    chassis.setPose(0,0,0);
    chassis.moveToPoint(0,12,2000);
    wallReset(); // Explicit partial playback/error, never silently skipped.
    chassis.moveToPoint(100,100,2000);
}
void busyLift() {
    chassis.setPose(0,0,0);
    cascade_bringup::moveToHeight(20,1000);
    cascade_bringup::moveToHeight(6,1000); // Latest target replaces the pending raise.
    waitAuton(1500);
}
