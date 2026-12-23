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
    static IntakeLiftDelay intakeLift(cascade_bringup::intakeCarryDelayMs);
    const auto generation = cascade_bringup::captureLiftGeneration();
    claw_.service(cascade_bringup::consumeDriverHomeContact());
    const auto trip = claw_.closeTripToken();
    const bool carryAllowed = trip != 0 && cascade_bringup::canMoveToCarryHeightInAutonomous(generation);
    if (intakeLift.update(pros::millis(), trip, generation, carryAllowed))
        cascade_bringup::moveToCarryHeightInAutonomous(generation);
}
} // namespace robot
