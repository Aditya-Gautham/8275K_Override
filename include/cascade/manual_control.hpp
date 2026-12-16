#pragma once

#include <array>
#include <algorithm>

// Pure controller logic; no hardware access and no dependency on height feedback.
namespace cascade_manual {
inline constexpr int driverVoltageMv = 12000;

struct DriverInputs {
    bool enabled = false;
    bool positive = false;
    bool negative = false;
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
    void update(const DriverInputs& input) {
        stop();
        if (!input.enabled) return;
        const int voltage = input.positive == input.negative ? 0 : input.positive ? driverVoltageMv : -driverVoltageMv;
        setVoltage(voltage);
    }
    void setVoltage(int voltage) {
        state_.enabled = true;
        voltage = std::clamp(voltage, -12000, 12000);
        for (unsigned i = 0; i < state_.commandMv.size(); ++i) {
            state_.commandMv[i] = state_.reversed[i] ? -voltage : voltage;
        }
    }
    void stop() { state_.commandMv.fill(0); state_.enabled = false; }
    State state() const { return state_; }
  private:
    State state_;
};
} // namespace cascade_manual
