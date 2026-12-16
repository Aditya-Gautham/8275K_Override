#pragma once

#include <atomic>
#include <optional>
#include "pros/motors.hpp"
#include "robot/drive_bringup_config.hpp"

namespace robot::subsystems {
struct RatchetClawConfig {
    int port = drive_bringup::pending::clawMotorPort;
    bool reversed = false; // Provisional: confirm forward intakes on the robot.
    int intakeVoltageMv = 12000;
    int openVelocityRpm = 12;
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
    enum class Mode { Stopped, Intaking, Opening };
    RatchetClawConfig config_;
    std::optional<pros::Motor> motor_; // No device setup before initialize().
    std::atomic<Mode> mode_ {Mode::Stopped};
    // Driver-task only. A held button cannot start opening on entry/reconnect.
    bool intakeWasHeld_ = false, openNeedsRelease_ = false;
};
} // namespace robot::subsystems
