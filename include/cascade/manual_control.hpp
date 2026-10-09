#pragma once

#include <array>

// Pure controller logic; no hardware access and no dependency on height feedback.
namespace cascade_manual {
struct DriverInputs {
    bool enabled = false;
    bool positive = false;
    bool negative = false;
    bool reverse = false;
    bool capture = false;
};
struct State {
    std::array<bool, 3> reversed {false, false, false};
    std::array<int, 3> commandMv {};
    bool enabled = false;
};
class Controller {
  public:
    explicit Controller(std::array<bool, 3> reversals = {false, false, false}) {
        state_.reversed = reversals;
    }
    // Returns a capture request on an enabled X rising edge.
    bool update(const DriverInputs& input) {
        const bool reverse = input.reverse && !previous_.reverse;
        const bool capture = input.capture && !previous_.capture;
        // Consume edges even while powered/disabled; ignored presses never queue.
        previous_ = input;
        stop();
        if (!input.enabled) return false;
        state_.enabled = true;
        if (!input.positive && !input.negative) {
            if (reverse) for (auto& reversed : state_.reversed) reversed = !reversed;
        }
        const int voltage = input.positive == input.negative ? 0 : input.positive ? 12000 : -12000;
        for (unsigned i = 0; i < state_.commandMv.size(); ++i) {
            state_.commandMv[i] = state_.reversed[i] ? -voltage : voltage;
        }
        return capture;
    }
    void stop() { state_.commandMv.fill(0); state_.enabled = false; }
    State state() const { return state_; }
  private:
    State state_;
    DriverInputs previous_;
};
} // namespace cascade_manual
