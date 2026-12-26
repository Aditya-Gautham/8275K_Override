#pragma once

#include <atomic>
#include <cstdint>
#include <optional>
#include "pros/motors.hpp"
#include "pros/rotation.hpp"
#include "subsystems/claw_config.hpp"

namespace robot { class Superstructure; }
namespace robot::subsystems {
// Sole P3/P2 owner. The persistent output task owns all runtime motor writes.
class Claw {
  public:
    enum class PositionState { Idle, Closing, Opening, OpenHold, Centering,
                               CenterSettling, CenterHold, SensorFault, Timeout, MotorFault };
    static constexpr int invalidAngleCdeg = 36000;
    explicit Claw(ClawConfig config = {}) : config_(config), pid_(config.pid) {}
    void initialize();
    // Nonblocking, enabled-autonomous only. True means the command was
    // accepted, not that the jaws moved or a pin was captured.
    bool open(); // Same action as R2.
    bool close(ClawCloseOptions options = {}); // Continuous grip; no angle target.
    bool matchload(); // Same jaw-only action as R1's matchload; does not lower the lift.
    void beginDriverControl(bool closeHeld, bool openHeld);
    void updateDriverInput(bool enabled, bool closeHeld, bool openHeld);
    void stop();
    void service(bool driverHomeContact = false); // Persistent output task only.
    bool closing() const { return positionState() == PositionState::Closing; } // Not pin detection.
    uint32_t closeTripToken() const; // Zero until a valid current trip on this close attempt.
    PositionState positionState() const { return positionState_.load(); }
    int angleCdeg() const { return angleCdeg_.load(); } // Absolute sensor angle, 0–35999, or invalidAngleCdeg.
    bool connected();

  private:
    friend class ::robot::Superstructure;
    enum class Request : uint32_t { Stop, Driver, Close, Open, Matchload };
    static constexpr uint32_t kindMask = 7, flagsMask = 31;
    static constexpr uint32_t initialR1Held = 8, initialR2Held = 16; // Driver requests only.
    static constexpr uint32_t skipLiftAssist = 8, fullCloseVoltage = 16; // Close requests only.
    static uint32_t nextRequest(uint32_t previous, Request kind, uint32_t flags = 0);
    bool publishAutonomous(Request kind, uint32_t flags = 0);
    bool publishAutonomousIfCurrent(uint32_t previous, Request kind, uint32_t flags = 0);
    bool openIfCurrent(uint32_t previous) { return publishAutonomousIfCurrent(previous, Request::Open); }
    bool ensureHoldMode();
    bool brake();
    ClawConfig config_;
    claw_pid::Controller pid_;
    std::optional<pros::Motor> motor_; // No device setup before initialize().
    std::optional<pros::Rotation> rotation_;
    std::atomic<PositionState> positionState_ {PositionState::Idle};
    std::atomic<int> angleCdeg_ {invalidAngleCdeg};
    // Upper bits identify the request; driver payloads from old control
    // sessions cannot be consumed by a new one.
    std::atomic<uint32_t> requested_ {0}, driverFrame_ {0}, driverUpdated_ {0};
    std::atomic<uint32_t> trippedRequest_ {0}, activeTrip_ {0};
    uint32_t seenRequest_ = 0;
    bool needsBrake_ = true;
    bool holdConfigured_ = false;
    // Owned by service(), not the competition callbacks.
    uint32_t tripSequence_ = 0;
    Request driverGoal_ = Request::Stop;
    bool r1WasHeld_ = true, r2WasHeld_ = true;
    bool targetFinished_ = false, aborted_ = false;
};
} // namespace robot::subsystems
