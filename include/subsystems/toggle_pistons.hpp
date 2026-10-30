#pragma once

#include <atomic>
#include <cstdint>
#include "pros/adi.hpp"

namespace robot::subsystems {
enum class TogglePosition { Up, Down };
struct TogglePistonsConfig {
    std::uint8_t port = 'G';
    // Operator-requested polarity correction: true retracts (UP), false vents (DOWN).
    // Recheck startup and deployment physically after downloading this change.
    bool upValue = true;
};

// One valve commands both pistons. Position is commanded, not measured.
class TogglePistons {
  public:
    explicit TogglePistons(TogglePistonsConfig config = {});
    TogglePistons(const TogglePistons&) = delete;
    TogglePistons& operator=(const TogglePistons&) = delete;
    void initialize(); // Once per program run, UP. Pre-match explicitly calls raise().
    void raise();      // Pressurize/retract both pistons: UP.
    void deploy();     // Release air; bands lower both toggles: DOWN.
    void toggle();
    TogglePosition position() const;
    void beginDriverControl(bool r2Held); // Consume an R2 held at entry; retain position.
    void updateDriverInput(bool enabled, bool r2Held);

  private:
    void command(TogglePosition position);
    TogglePistonsConfig config_;
    pros::adi::DigitalOut valve_;
    std::atomic<TogglePosition> position_ {TogglePosition::Up};
    bool initialized_ = false;
    bool r2WasHeld_ = false;
};
} // namespace robot::subsystems
