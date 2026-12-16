#pragma once

#include <atomic>
#include <cstdint>
#include <optional>
#include "pros/adi.hpp"

namespace robot::subsystems {
enum class ClawPosition { Open, Closed };
struct ClawConfig {
    std::uint8_t port = 'H';
    bool closedValue = false; // Observed plumbing: false = closed, true = open.
    bool enabled = true; // False: no valve device, output task, or controls.
};

// Sole owner of the claw valve. Position is commanded, not physically measured.
// Firmware instances outlive the persistent output task started by initialize().
class Claw {
  public:
    explicit Claw(ClawConfig config = {});
    Claw(const Claw&) = delete;
    Claw& operator=(const Claw&) = delete;
    void initialize(); // once per run; mode transitions do not reopen the claw
    void open();
    void close();
    void toggle();
    // Scheduled open/close: fires `delayMs` after the call, in parallel with the
    // drive motion the route is blocked in. Write it BEFORE the motion:
    //     manualClaw.openIn(350);                 // opens 350 ms after the move starts
    //     chassis.moveToPoint(22, -1, 650, {...});
    // One pending command at a time (a new call replaces it). The autonomous
    // output task calls service() every 5 ms; driver entry and routine
    // start/end cancel anything pending, so nothing fires late into driver.
    void openIn(std::uint32_t delayMs);
    void closeIn(std::uint32_t delayMs);
    void cancelScheduled();
    bool scheduledPending() const;
    bool service(std::uint32_t nowMs); // fires a due scheduled command; true when it fired
    ClawPosition position() const;
    bool enabled() const { return config_.enabled; }
    void beginDriverControl(bool bHeld); // consume any button held on driver entry
    void beginAutonomousControl(); // Release driver ownership; keep the valve command.
    // Returns true only when this enabled-driver press toggled the valve.
    bool updateDriverInput(bool enabled, bool bHeld);

    // Opt-in, request-scoped autonomous release. Normal commands/B never wait
    // on this feature: they supersede its ticket, even for the same position.
    std::uint32_t armAutomaticRelease();
    bool automaticReleaseCurrent(std::uint32_t ticket) const;
    bool openAutomaticRelease(std::uint32_t ticket);
    bool automaticReleaseQueued(std::uint32_t ticket) const;
    bool automaticReleaseApplied(std::uint32_t ticket) const; // Valve command serviced, not piston arrival.
    void cancelAutomaticRelease(std::uint32_t ticket);
    void cancelAutomaticRelease();
    void serviceOutput(); // Sole runtime valve writer; called explicitly by host tests.

  private:
    void command(ClawPosition position);
    bool callerOwnsCommands() const;
    static void outputTask(void* context);
    static constexpr std::uint32_t openBit = 1, armedBit = 2, automaticBit = 4,
                                   previousOpenBit = 8, bHeldBit = 16, flagMask = 31;
    static std::uint32_t nextRevision(std::uint32_t value);
    ClawConfig config_;
    std::optional<pros::adi::DigitalOut> valve_;
    // Position and ticket revision publish together without a callback-held lock.
    std::atomic<std::uint32_t> intent_ {32};
    std::atomic<std::uint32_t> appliedAutomaticIntent_ {0};
    std::atomic<void*> driverTask_ {nullptr}; // Reject late writes from an old autonomous task.
    std::atomic<int> scheduled_ {0}; // 0 none, 1 open, 2 close
    std::atomic<std::uint32_t> scheduledDelayMs_ {0};
    std::atomic<std::uint32_t> scheduledDueMs_ {0}; // 0 = not stamped yet (stamped on first service)
    std::atomic<bool> initialized_ {false};
    ClawPosition appliedPosition_ = ClawPosition::Closed; // Output-task-owned.
};
} // namespace robot::subsystems
