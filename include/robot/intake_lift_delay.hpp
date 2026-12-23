#pragma once

#include <cstdint>
#include <optional>

namespace robot {
// One instance per control loop. Any loss of eligibility or lift ownership
// drops the assist; an old capture cannot restart it when the lift frees up.
class IntakeLiftDelay {
  public:
    constexpr explicit IntakeLiftDelay(uint32_t delayMs) : delayMs_(delayMs) {}

    bool pending() const { return capturedAt_.has_value(); }
    bool update(uint32_t now, uint32_t trip, unsigned generation, bool eligible) {
        const bool newTrip = trip != 0 && trip != lastTrip_;
        if (newTrip) lastTrip_ = trip;
        if (!eligible || trip == 0 || newTrip || generation != generation_) capturedAt_.reset();
        if (!eligible) return false;
        if (newTrip) {
            capturedAt_ = now;
            generation_ = generation;
        }
        if (!pending() || uint32_t(now - *capturedAt_) < delayMs_) return false;
        capturedAt_.reset();
        return true;
    }

  private:
    uint32_t delayMs_;
    std::optional<uint32_t> capturedAt_;
    uint32_t lastTrip_ = 0;
    unsigned generation_ = 0;
};
} // namespace robot
