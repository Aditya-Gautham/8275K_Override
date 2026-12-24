#include "robot/superstructure.hpp"
#include "robot/competition.hpp"

robot::Superstructure superstructure;

namespace robot {
using namespace subsystems::cascade_config;

void Superstructure::initialize() {
    cascade_.initialize(activeToggle_);
    claw_.initialize();
}

void Superstructure::stop() {
    claw_.stop();
    cascade_.stop(); // Also invalidates requests on shared P20.
}

bool Superstructure::startLowerToBottom(uint32_t timeoutMs, subsystems::LowerToBottomOptions options) {
    return cascade_.startScoringDescent(timeoutMs, options, claw_.requested_.load());
}

void Superstructure::beginDriverControl(bool closeHeld, bool openHeld) {
    closeWasHeld_ = closeHeld;
    driverCarry_ = IntakeLiftDelay(intakeCarryDelayMs);
    claw_.beginDriverControl(closeHeld, openHeld);
}

Superstructure::DriverClawSample Superstructure::updateDriverClaw(bool enabled, bool closeHeld, bool openHeld) {
    // Read the existing trip before publishing a new button edge.
    const DriverClawSample sample{claw_.closeTripToken(), closeHeld && !closeWasHeld_, openHeld};
    closeWasHeld_ = closeHeld;
    claw_.updateDriverInput(enabled, closeHeld, openHeld);
    return sample;
}

void Superstructure::updateDriverLift(const cascade_manual::DriverInputs& lift, bool homePressed,
                                      DriverClawSample claw) {
    cascade_.updateDriverInputs(lift, homePressed);
    const bool carryAllowed = !DRIVER_SETUP_ALIGNMENT && !claw.openHeld && !claw.closePressed &&
        lift.enabled && !lift.positive && !lift.negative && !homePressed && !cascade_.returnHomeActive();
    if (driverCarry_.update(pros::millis(), claw.closeTrip, cascade_.captureLiftGeneration(), carryAllowed) &&
        claw_.closeTripToken() == claw.closeTrip)
        cascade_.moveToHeightInDriver(intakeCarryHeightIn);
}

void Superstructure::serviceClaw() {
    const auto generation = cascade_.captureLiftGeneration();
    if (const auto request = cascade_.consumeClawRelease()) claw_.openIfCurrent(*request);
    claw_.service(cascade_.consumeDriverHomeContact());
    const auto trip = claw_.closeTripToken();
    const bool carryAllowed = trip != 0 && cascade_.canMoveToCarryHeightInAutonomous(generation);
    if (autonCarry_.update(pros::millis(), trip, generation, carryAllowed))
        cascade_.moveToCarryHeightInAutonomous(generation);
}
} // namespace robot
