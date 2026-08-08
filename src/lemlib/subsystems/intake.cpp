#include "main.h"
#include "pros/motors.h"

Intake::Intake(pros::Motor& bottomMotor, pros::Motor& middleMotor, pros::Motor& topMotor, pros::Optical colorSensor_, pros::adi::DigitalOut intakePneumatic_)
        :   bottomIntakeMotor(bottomMotor),
            middleIntakeMotor(middleMotor),
            topIntakeMotor(topMotor),
            colorSensor(colorSensor_),
            intakePneumatic(intakePneumatic_) {}

void Intake::calibrate(bool red) {
    colorSortActive = true;
    intakePneumaticV(0);
    intakePneumaticActive = true;
    bottomIntakeMotor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
    middleIntakeMotor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
    topIntakeMotor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
    //if (red) { redColorSort(); }
    //else { blueColorSort(); }
}

void Intake::moveBottomIntake(double velocity){
    desiredBottomVelocity = velocity;
    bottomIntakeMotor.move_velocity(velocity);
}

void Intake::moveMiddleIntake(double velocity){
    middleIntakeMotor.move_velocity(velocity);
}

void Intake::moveTopIntake(double velocity){
    topIntakeMotor.move_velocity(velocity);
}

void Intake::intakePneumaticV(int value) {
    intakePneumatic.set_value(value);
}

void Intake::hoard() {
    bottomIntakeMotor.move_voltage(12000);
    middleIntakeMotor.move_voltage(12000);
    topIntakeMotor.move_voltage(12000);
}

void Intake::outtakeSkills() {
    //moveBottomIntake(-600);
    //moveMiddleIntake(-600);
    //moveTopIntake(-600);
    bottomIntakeMotor.move_voltage(-3000);
    middleIntakeMotor.move_voltage(-5000);
    topIntakeMotor.move_voltage(-4000);
}

void Intake::outtake() {
    //moveBottomIntake(-600);
    //moveMiddleIntake(-600);
    //moveTopIntake(-600);
    bottomIntakeMotor.move_voltage(-12000);
    middleIntakeMotor.move_voltage(-12000);
    topIntakeMotor.move_voltage(-12000);
}

void Intake::outtakeAuton() {
    bottomIntakeMotor.move_voltage(-5000);
    middleIntakeMotor.move_voltage(-7000);
    topIntakeMotor.move_voltage(-10000);
}

void Intake::outtakeAutonSkills() {
    bottomIntakeMotor.move_voltage(-6000);
    middleIntakeMotor.move_voltage(-8000);
    //topIntakeMotor.move_voltage(-12000);
}

void Intake::outtakeAutonSkillsSlow() {
    bottomIntakeMotor.move_voltage(-3000);
    middleIntakeMotor.move_voltage(-4000);
    topIntakeMotor.move_voltage(-3000);
}

void Intake::outtakeAutonSkillsTop() {
    bottomIntakeMotor.move_voltage(-6000);
    middleIntakeMotor.move_voltage(-7000);
    topIntakeMotor.move_voltage(-7000);
}

void Intake::intakeOutSkills2() {
    bottomIntakeMotor.move_voltage(-3000);
    middleIntakeMotor.move_voltage(-5000);
    topIntakeMotor.move_voltage(-1000);
}

void Intake::middleGoal() {
  bottomIntakeMotor.move_voltage(12000);
    middleIntakeMotor.move_voltage(12000);
    topIntakeMotor.move_voltage(-12000);
}

void Intake::middleGoalSplit() {
    bottomIntakeMotor.move_voltage(9000);
    middleIntakeMotor.move_voltage(7000);
    topIntakeMotor.move_voltage(-4000);
}

void Intake::longGoal() {
    moveBottomIntake(600);
    moveMiddleIntake(600);
    moveTopIntake(600);
}

void Intake::stopIntake() {
    moveBottomIntake(0);
    moveMiddleIntake(0);
    moveTopIntake(0);
}

void Intake::setHold() {
    bottomIntakeMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    middleIntakeMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    topIntakeMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
}

void Intake::setCoast() {
    bottomIntakeMotor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
    middleIntakeMotor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
    topIntakeMotor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
}

void Intake::intakeOutAuton() {
    //
    bottomIntakeMotor.move_voltage(8000);
    middleIntakeMotor.move_voltage(8000);
    topIntakeMotor.move_voltage(-6000);

    //moveBottomIntake(175);
    //moveMiddleIntake(200);
    //moveTopIntake(250);
    //moveTopIntake(400);
    //moveTopIntake(300);
    //just for skills
    //moveTopIntake(-75);
}

void Intake::intakeOutAutonSWP() {
    bottomIntakeMotor.move_voltage(8000);
    middleIntakeMotor.move_voltage(7000);
    topIntakeMotor.move_voltage(-3800);
}

void Intake::intakeOutAutonSlow() {
   /* moveBottomIntake(-10);
    moveMiddleIntake(-150);
    //moveTopIntake(250);
    //moveTopIntake(400);
    //moveTopIntake(300);
    moveTopIntake(-50);*/
    bottomIntakeMotor.move_voltage(-4000);
    middleIntakeMotor.move_voltage(-7000);
    topIntakeMotor.move_voltage(-12000);
}

void Intake::intakeOutSkills() {
    bottomIntakeMotor.move_voltage(5000);
    middleIntakeMotor.move_voltage(5000);
    topIntakeMotor.move_voltage(-3100);
}

void Intake::skillsMiddleGoalDriver() {
    bottomIntakeMotor.move_voltage(5000);
    middleIntakeMotor.move_voltage(4600);
    topIntakeMotor.move_voltage(-2700);
}

void Intake::intakeOutSkillsSlow() {
    bottomIntakeMotor.move_voltage(5000);
    middleIntakeMotor.move_voltage(7000);
    topIntakeMotor.move_voltage(-3000);
}


void Intake::intakePneumaticChange() {
    if (intakePneumaticActive) {
        intakePneumaticV(1);
        intakePneumaticActive = false;
    }
    else {
        intakePneumaticV(0);
        intakePneumaticActive = true;
    }
}

bool Intake::colorDetected(bool red) {
    if (red) {
        // red alliance - detecting against blue
        if ((colorSensor.get_hue() >= 350 || colorSensor.get_hue() <= 10) 
        /*&& (colorSensor.get_saturation() >= 0.6 && colorSensor.get_saturation() <= 1) 
        && (colorSensor.get_proximity() >= 250)*/) {
            return true;
        }
    }
    else {
        // blue alliance - detecting against red
        if ((colorSensor.get_hue() >= 200 && colorSensor.get_hue() <= 240) 
        /*&& (colorSensor.get_saturation() >= 0.5 && colorSensor.get_saturation() <= 0.9) 
        && (colorSensor.get_proximity() >= 250)*/) {
            return true;
        }
    }
    return false;
}

void Intake::redColorSort() {
    colorSensor.set_led_pwm(100);
    colorSensor.set_integration_time(5);
    while (colorSortActive) {
        if (colorDetected(true)) {
            while (colorDetected(true)) {
                outtake();
                pros::delay(10);
            } 
            pros::delay(250);
            stopIntake();
        } 
        pros::delay(10);
    }
}

void Intake::blueColorSort() {
    colorSensor.set_led_pwm(100);
    colorSensor.set_integration_time(5);
    while (colorSortActive) {
        if (colorDetected(false)) {
            while (colorDetected(false)) {
                outtake();
                pros::delay(10);
            } 
            pros::delay(250);
            stopIntake();
        } 
        pros::delay(10);
    }
}


void Intake::intakeJam(bool async) {
    if (async) {
        pros::Task task([this]() { intakeJam(false); });
        return;
    } 
    int timer = 0;
    while (!driverControl) {
        // Check if bottom intake is trying to run forward but is jammed (low actual velocity)
        if (bottomIntakeMotor.get_target_velocity(0) > 0 && bottomIntakeMotor.get_actual_velocity(0) < 25) {
            timer += 10;
        }
        else {
            timer = 0;
        }
        
        // If jam detected for 200ms, unjam by reversing bottom motors only
        if (timer > 200) {
            // Increment jam count if tracking is active
            if (jamTrackingActive) {
                jamCount++;
            }
            
            // Store the desired bottom velocity before unjamming
            double savedBottomVelocity = desiredBottomVelocity;
            
            // Reverse only the bottom motors for unjamming (don't update desiredBottomVelocity)
            bottomIntakeMotor.move_velocity(-600);
            pros::delay(175);
            
            // Restore the desired bottom velocity
            // Check if desiredBottomVelocity changed during the delay (autonomous code updated it)
            // If it did, use the new value; otherwise use the saved value
            double velocityToRestore = (desiredBottomVelocity != savedBottomVelocity) ? desiredBottomVelocity : savedBottomVelocity;
            bottomIntakeMotor.move_velocity(velocityToRestore);
            desiredBottomVelocity = velocityToRestore;
            
            // Reset timer
            timer = 0;
        }
        
        pros::delay(10);
    }
}

void Intake::startJamTracking() {
    jamTrackingActive = true;
    jamCount = 0; // Reset count when starting new tracking session
}

void Intake::stopJamTracking() {
    jamTrackingActive = false;
}

void Intake::resetJamCount() {
    jamCount = 0;
}

int Intake::getJamCount() {
    return jamCount;
}

int Intake::getJamDelay(int baseDelay) {
    // Add 200ms per jam to compensate for time lost during unjamming
    return baseDelay + (jamCount * 200);
}