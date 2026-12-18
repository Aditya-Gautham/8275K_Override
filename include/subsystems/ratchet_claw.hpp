#pragma once

#include <atomic>
#include <optional>
#include "pros/motors.hpp"
#include "robot/driver_controls.hpp"

namespace robot::subsystems {
struct RatchetClawConfig {
    int port = drive_bringup::pending::clawMotorPort;
    bool reversed = false; // Provisional: confirm forward intakes on the robot.
    int intakeVoltageMv = 12000;
    int openVoltageMv = 12000;
};

// Driver-only P3 motor owner. Intake latches; opening runs only while commanded.
class RatchetClaw {
  public:
    explicit RatchetClaw(RatchetClawConfig config = {}) : config_(config) {}
    void initialize();
    void beginDriverControl(bool intakeHeld, bool openHeld);
    void updateDriverInput(bool enabled, bool intakeHeld, bool openHeld);
    void stop();
    bool intaking() const { return mode_.load() == Mode::Intaking; } // Not pin detection.
    bool connected();

  private:
    using Mode = driver_controls::ClawMode;
    RatchetClawConfig config_;
    std::optional<pros::Motor> motor_; // No device setup before initialize().
    std::atomic<Mode> mode_ {Mode::Stopped};
    driver_controls::ClawButtons buttons_; // Edge history is owned by the driver task.
};
} // namespace robot::subsystems
