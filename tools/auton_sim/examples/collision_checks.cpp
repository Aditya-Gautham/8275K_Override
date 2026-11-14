// HOST-ONLY acceptance fixtures. Never part of firmware or the auton selector.
void freeMotionComparison() {
    chassis.setPose(-35,-25,0);
    chassis.moveToPoint(-35,-5,2000);
    chassis.moveToPoint(-35,-25,2000,{.forwards=false});
    chassis.turnToHeading(90,1500);
    chassis.swingToHeading(0,lemlib::DriveSide::LEFT,1500);
    chassis.moveToPoint(-35,-25,2000);
    chassis.turnToHeading(0,1500);
    uint8_t bytes[]="-35,-25,60\n-35,-20,60\n-35,-15,60\n-35,-10,60\n-35,-5,0\n-35,0,0\nendData\n";
    asset path={bytes,sizeof(bytes)};
    chassis.follow(path,6,2000,true);
}
void blockedWall() {
    chassis.setPose(45,-30,90);
    chassis.moveToPoint(95,-30,1500);
    chassis.moveToPoint(45,-30,1500,{.forwards=false});
}
void resetWhileBlocked() {
    chassis.setPose(45,-30,90);
    chassis.moveToPoint(95,-30,1000);
    const auto p=chassis.getPose();
    chassis.setPose(p.x-20,p.y+10,p.theta+90);
    pros::delay(50);
    chassis.driveStraight(-8,1500);
}
void invalidCollisionStart() {
    chassis.setPose(69,0,0);
    chassis.moveToPoint(69,20,1000);
}
void sixtySecondCollisionRun() {
    chassis.setPose(45,-30,90);
    chassis.moveToPoint(95,-30,60000);
}
