// Host-only driveStraight acceptance fixtures. No robot flashing or measured data.
void forwardZero() { startPose(0,0,0); chassis.driveStraight(4,1000); }
void reverseZero() { startPose(0,0,0); chassis.driveStraight(-4,1000); }
void forwardEast() { startPose(0,0,90); chassis.driveStraight(4,1000); }
void reverseEast() { startPose(0,0,90); chassis.driveStraight(-4,1000); }
void forwardDiagonal() { startPose(0,0,137); chassis.driveStraight(4,1000); }
void reverseDiagonal() { startPose(0,0,137); chassis.driveStraight(-4,1000); }
void forwardWrap() { startPose(0,0,359); chassis.driveStraight(4,1000); }
void reverseWrap() { startPose(0,0,359); chassis.driveStraight(-4,1000); }
void reverseAfterTurn() {
    startPose(0,0,0);
    chassis.turnToHeading(137,1500,{.pidSelector=2});
    chassis.driveStraight(-4,1000);
}
