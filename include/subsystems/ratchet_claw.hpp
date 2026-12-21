#pragma once

#include <atomic>
#include <cstdint>
#include <optional>
#include "pros/motors.hpp"
#include "robot/driver_controls.hpp"

namespace robot::subsystems {
struct RatchetClawConfig {
    int port = drive_bringup::pending::clawMotorPort;
    bool reversed = false; // Provisional: confirm forward intakes on the robot.
    int intakeVoltageMv = 12000;
    int openVoltageMv = 12000;
    int intakeCurrentWallMa = 1000; // Capture detection only; does not affect voltage.
    uint32_t intakeSpinupMs = 100;
    uint32_t intakeWallConfirmMs = 60;
    uint32_t intakeCurrentMaxGapMs = 30; // Do not count gaps as sustained current.
};

// P3 owner. Callers publish intents; the persistent output task owns all
// runtime motor writes and intake timing.
class RatchetClaw {
  public:
    enum class IntakeLimit { None, CurrentWall, CurrentUnavailable };
    explicit RatchetClaw(RatchetClawConfig config = {}) : config_(config) {}
    void initialize();
    // Nonblocking, enabled-autonomous only. True means the command was
    // accepted, not that the jaws moved or a pin was captured.
    // Each accepted intake() starts a new capture check at full voltage.
    bool intake();
    // Autonomous only: latch full intake voltage without a capture check.
    // Use briefly, until intake(), outtake(), stop(), or the route ends.
    bool intakeOverride();
    bool outtake(); // Latch reverse until intake(), stop(), or the route ends.
    void beginDriverControl(bool intakeHeld, bool openHeld);
    void updateDriverInput(bool enabled, bool intakeHeld, bool openHeld);
    // Once per confirmed driver intake, after the motor command succeeds.
    bool consumeDriverCapture();
    bool consumeAutonomousCapture(); // Same one-shot, scoped to the autonomous intake job.
    // Non-consuming read for routes waiting on the current intake job. Only
    // confirms after a successful motor command, not a verified pin.
    bool autonomousCaptureConfirmed();
    void stop();
    void service(); // Call only from the persistent output task.
    bool intaking() const { return mode_.load() == Mode::Intaking; } // Not pin detection.
    bool opening() const { return mode_.load() == Mode::Opening; }
    IntakeLimit intakeLimit() const { return intakeLimit_.load(); }
    int intakeCurrentMa() const { return intakeCurrentMa_.load(); } // -1 if unavailable.
    bool connected();

  private:
    using Mode = driver_controls::ClawMode;
    enum class Request : uint32_t { Stop, Driver, Intake, Outtake };
    static constexpr uint32_t kindMask = 3, flagsMask = 15;
    static constexpr uint32_t overrideFlag = 4; // Used only with Request::Intake.
    static uint32_t nextRequest(uint32_t previous, Request kind, uint32_t flags = 0);
    bool publishAutonomous(Request kind, uint32_t flags = 0);
    void brake();
    void resetIntake(uint32_t now);
    IntakeLimit checkIntakeCurrent(uint32_t now);
    RatchetClawConfig config_;
    std::optional<pros::Motor> motor_; // No device setup before initialize().
    std::atomic<Mode> mode_ {Mode::Stopped};
    std::atomic<IntakeLimit> intakeLimit_ {IntakeLimit::None};
    std::atomic<int> intakeCurrentMa_ {-1};
    // Upper bits identify the request; driver payloads from old control
    // sessions cannot be consumed by a new one.
    std::atomic<uint32_t> requested_ {0}, driverFrame_ {0}, driverUpdated_ {0};
    std::atomic<uint32_t> driverCaptureJob_ {0}, autonomousCaptureJob_ {0};
    std::atomic<uint32_t> confirmedAutonomousIntakeJob_ {0};
    uint32_t seenRequest_ = 0;
    bool needsBrake_ = false;
    // Owned by service(), not the competition callbacks.
    uint32_t intakeStarted_ = 0, lastCurrentSample_ = 0;
    std::optional<uint32_t> currentWallSince_;
    driver_controls::ClawButtons buttons_;
};
} // namespace robot::subsystems
