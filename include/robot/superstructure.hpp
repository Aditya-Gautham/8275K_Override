#pragma once

#include "robot/intake_lift_delay.hpp"
#include "subsystems/active_toggle.hpp"
#include "subsystems/cascade.hpp"
#include "subsystems/claw.hpp"

namespace robot {
// Owns all mechanisms; coordinates claw capture, lift carry and matchload.
class Superstructure {
  public:
    struct DriverClawSample {
        uint32_t closeTrip;
        bool closePressed;
        bool openHeld;
    };

    void initialize();
    void stop();
    void serviceClaw(); // Persistent output task only.
    // Enabled-auto, nonblocking. Open once below the supplied height while
    // descending, then keep lowering to the bottom switch.
    bool startLowerToBottom(uint32_t timeoutMs, subsystems::LowerToBottomOptions options);

    void beginDriverControl(bool closeHeld, bool openHeld);
    // Claw input is independent of drivetrain handoff; lift publishes separately.
    DriverClawSample updateDriverClaw(bool enabled, bool closeHeld, bool openHeld);
    void updateDriverLift(const cascade_manual::DriverInputs& lift, bool homePressed, DriverClawSample claw);

    subsystems::Claw& claw() { return claw_; }
    subsystems::Cascade& cascade() { return cascade_; }
    subsystems::ActiveToggle& activeToggle() { return activeToggle_; }

  private:
    subsystems::ActiveToggle activeToggle_;
    subsystems::Cascade cascade_;
    subsystems::Claw claw_;
    IntakeLiftDelay driverCarry_{subsystems::cascade_config::intakeCarryDelayMs};
    IntakeLiftDelay autonCarry_{subsystems::cascade_config::intakeCarryDelayMs};
    bool closeWasHeld_ = true; // Driver-loop owned.
};
} // namespace robot

extern robot::Superstructure superstructure;
