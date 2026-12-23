#pragma once

#include <cstdint>
#include "cascade/manual_control.hpp"
#include "robot/config.hpp"

// The real driver loop samples these controls in stages, with a separate
// handoff gate for drive/lift and an independent safety gate for the claw.
// Keep the decisions pure so the simulator can sample all inputs together.
namespace driver_controls {
struct Axes { int throttle, steer; };
constexpr Axes drive(int leftY, int rightX) {
    const bool centered = leftY > -cfg::JOYSTICK_DEADBAND && leftY < cfg::JOYSTICK_DEADBAND;
    return {centered ? 0 : leftY, rightX}; // LemLib applies the expo curves afterward.
}

constexpr cascade_manual::DriverInputs lift(bool enabled, int l1, int l2) {
    // Pass both buttons through: either cancels homing, both stop the motor.
    return {enabled, l1 == 1, l2 == 1};
}

class HomeButton {
  public:
    constexpr bool update(bool enabled, int b) {
        const bool pressed = enabled && b == 1 && !held_;
        held_ = !enabled || b != 0; // Only a valid release arms the next B edge.
        return pressed;
    }
    constexpr bool operator==(const HomeButton&) const = default;

  private:
    bool held_ = true;
};

enum class ClawMode { Opening = -1, Stopped = 0, Intaking = 1 };

class ClawButtons {
  public:
    static constexpr std::uint32_t outtakeMs = 1000;
    constexpr void begin(bool r1, bool r2) {
        intakeWasHeld_ = r1;
        openNeedsRelease_ = r2;
        openingStarted_ = 0;
    }

    // The owner stores the mode so an external motor stop clears the latch.
    constexpr ClawMode update(ClawMode previous, bool enabled, bool r1, bool r2,
                              std::uint32_t nowMs = 0) {
        if (!enabled) {
            begin(true, true); // Require release after a link or motor disconnect.
            return ClawMode::Stopped;
        }
        const bool pressed = r1 && !intakeWasHeld_;
        intakeWasHeld_ = r1;
        if (!r2) openNeedsRelease_ = false;
        if (previous == ClawMode::Opening)
            return std::uint32_t(nowMs - openingStarted_) < outtakeMs ?
                ClawMode::Opening : ClawMode::Stopped; // Drop any queued R1.
        if (r2 && !openNeedsRelease_) {
            openNeedsRelease_ = true;
            openingStarted_ = nowMs;
            return ClawMode::Opening;
        }
        if (!pressed) return previous;
        return previous == ClawMode::Intaking ? ClawMode::Stopped : ClawMode::Intaking;
    }
    constexpr bool operator==(const ClawButtons&) const = default;

  private:
    bool intakeWasHeld_ = true, openNeedsRelease_ = true;
    std::uint32_t openingStarted_ = 0;
};

struct Inputs {
    bool enabled = false;
    int leftY = 0, rightX = 0; // Raw V5 axes, -127 to 127.
    bool l1 = false, l2 = false, b = false, r1 = false, r2 = false;
};
struct Intent {
    int throttle, steer;
    bool raise, lower, home;
    int claw; // +1 latched R1, -1 timed R2 pulse, 0 hold.
};

// For consumers without separate hardware gates. A disabled sample clears
// all output and disarms B/R1/R2 until each has been released.
class Controller {
  public:
    constexpr Intent update(Inputs input, std::uint32_t nowMs = 0) {
        const auto axes = input.enabled ? drive(input.leftY, input.rightX) : Axes{};
        const auto manual = lift(input.enabled, input.l1, input.l2);
        const bool home = home_.update(input.enabled, input.b);
        mode_ = claw_.update(mode_, input.enabled, input.r1, input.r2, nowMs);
        return {axes.throttle, axes.steer, manual.enabled && manual.positive,
                manual.enabled && manual.negative, home, static_cast<int>(mode_)};
    }
    constexpr bool operator==(const Controller&) const = default;

  private:
    HomeButton home_;
    ClawButtons claw_;
    ClawMode mode_ = ClawMode::Stopped;
};
} // namespace driver_controls
