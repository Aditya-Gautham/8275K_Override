#include "robot/superstructure.hpp"
#include "robot/intake_lift_delay.hpp"
#include "subsystems/cascade.hpp"
#include "subsystems/cascade_config.hpp"

robot::Superstructure superstructure;

namespace robot {
void Superstructure::initialize() {
    cascade_bringup::initialize(activeToggle_);
    claw_.initialize();
}

void Superstructure::stop() {
    claw_.stop();
    cascade_bringup::stop(); // Also invalidates any request on shared P20.
}

void Superstructure::serviceClaw() {
    // Only the persistent output task touches this state.
    static IntakeLiftDelay intakeLift(cascade_bringup::intakeCarryDelayMs);
    const auto liftGeneration = cascade_bringup::captureLiftGeneration();
    claw_.service();
    const bool captured = claw_.consumeAutonomousCapture();
    const bool carryAllowed = (captured || intakeLift.pending()) && claw_.autonomousCaptureConfirmed() &&
                              cascade_bringup::canMoveToCarryHeightInAutonomous(liftGeneration);
    if (intakeLift.update(pros::millis(), captured, liftGeneration, carryAllowed))
        cascade_bringup::moveToCarryHeightInAutonomous(liftGeneration);
}
} // namespace robot
