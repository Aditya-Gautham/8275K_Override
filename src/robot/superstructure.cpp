#include "robot/superstructure.hpp"
#include "subsystems/cascade.hpp"

robot::Superstructure superstructure;

namespace robot {
void Superstructure::initialize() {
    cascade_bringup::initialize(activeToggle_);
    claw_.initialize();
}

void Superstructure::stop() {
    cascade_bringup::stop(); // Also invalidates any request on shared P20.
    claw_.stop();
}
} // namespace robot
