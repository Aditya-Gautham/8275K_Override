#pragma once

#include <atomic>
#include <cstdint>
#include "pros/adi.hpp"

namespace robot::subsystems {
enum class ClawPosition { Open, Closed };
struct ClawConfig {
    std::uint8_t port = 'H';
    bool closedValue = false; // Observed plumbing: false = closed, true = open.
};

// Sole owner of the claw valve. Position is commanded, not physically measured.
class Claw {
  public:
    explicit Claw(ClawConfig config = {});
    Claw(const Claw&) = delete;
    Claw& operator=(const Claw&) = delete;
    void initialize(); // once per run; mode transitions do not reopen the claw
    void open();
    void close();
    void toggle();
    ClawPosition position() const;
    void beginDriverControl(bool bHeld); // consume any button held on driver entry
    void beginAutonomousControl(); // Release driver ownership; keep the valve command.
    // Returns true only when this enabled-driver press toggled the valve.
    bool updateDriverInput(bool enabled, bool bHeld);

  private:
    void command(ClawPosition position);
    ClawConfig config_;
    pros::adi::DigitalOut valve_;
    std::atomic<ClawPosition> position_ {ClawPosition::Closed};
    std::atomic<void*> driverTask_ {nullptr}; // Reject late writes from an old autonomous task.
    bool initialized_ = false;
    bool bWasHeld_ = false;
};
} // namespace robot::subsystems
