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
    int retentionVoltageMv = 3000; // Inward voltage after the current wall latches.
    int intakeCurrentWallMa = 1000; // Provisional: tune against free intake and pin contact.
    uint32_t intakeSpinupMs = 100;
    uint32_t intakeWallConfirmMs = 60;
    uint32_t intakeCurrentMaxGapMs = 30; // Do not count gaps as sustained current.
    // Retention is not a one-way latch. While holding at retentionVoltageMv the
    // current is still checked on every output tick (5 ms). If it stays below
    // retentionReleaseMa for retentionReleaseConfirmMs the jaws are turning
    // freely again (the pin slipped or was never there), so intake returns to
    // intakeVoltageMv with a fresh spin-up window. The threshold has to sit
    // BELOW the stalled draw at the retention voltage (roughly a quarter of the
    // 12 V stall current) and ABOVE the free-running draw, or it will pulse
    // between the two voltages. Provisional: tune from the LIFT tab's mA
    // reading while it shows RETAIN. 0 keeps the old latched behaviour.
    int retentionReleaseMa = 250;
    uint32_t retentionReleaseConfirmMs = 100;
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
    bool intake();
    // Override intake: always intakeVoltageMv (12 V), with NO current trip and
    // no drop to the retention voltage, until intake(), outtake(), stop() or
    // the route ends. Use it for a grab that must squeeze at full power. It
    // stalls the motor at 12 V against a pin, so do not hold it for long.
    bool intakeOverride();
    bool outtake(); // Latch reverse until intake(), stop(), or the route ends.
    void beginDriverControl(bool intakeHeld, bool openHeld);
    void updateDriverInput(bool enabled, bool intakeHeld, bool openHeld);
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
    static constexpr uint32_t overrideFlag = 4; // With Request::Intake only: no current limit.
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
    uint32_t seenRequest_ = 0;
    bool needsBrake_ = false;
    // Owned by service(), not the competition callbacks.
    uint32_t intakeStarted_ = 0, lastCurrentSample_ = 0;
    std::optional<uint32_t> currentWallSince_;
    std::optional<uint32_t> currentFreeSince_; // Low draw while retaining: start of the release window.
    driver_controls::ClawButtons buttons_;
};
} // namespace robot::subsystems
