#pragma once

#include "subsystems/active_toggle.hpp"
#include "subsystems/ratchet_claw.hpp"

namespace robot {
// Owns the mechanisms above the drivetrain. The cascade adapter still owns
// the lift motors and arbitrates the active toggle's use of their shared P20.
class Superstructure {
  public:
    void initialize();
    void stop();
    void serviceClaw(); // Persistent output task only.
    subsystems::ActiveToggle& activeToggle() { return activeToggle_; }
    subsystems::RatchetClaw& claw() { return claw_; }

  private:
    subsystems::ActiveToggle activeToggle_;
    subsystems::RatchetClaw claw_;
};
} // namespace robot

extern robot::Superstructure superstructure;
