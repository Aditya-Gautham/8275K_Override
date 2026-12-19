#pragma once

#include <algorithm>
#include <cmath>

namespace toggle_color {
enum class Color { Unknown, Red, Blue, Yellow };
enum class Phase { Idle, Waiting, Seeking, Matched, SensorFault };
struct Band { double centerDeg, halfWidthDeg; };
struct Config {
    // Red wraps from 310° to 14°; orange and pale yellow stay in the yellow band.
    Band red {342, 32}, blue {220, 35}, yellow {50, 35};
    int minimumColorProximity = 60;
    int minimumSeekProximity = 151; // Proximity is an integer; require strictly over 150 to turn.
    double redMinimumSaturation = .50;
    double blueMinimumSaturation = .35;
    double yellowMinimumSaturation = .20;
    int voltageMv = 12000; // The adapter applies the same logical direction as L2.
};

inline bool validReading(double hue, double saturation, int proximity) {
    return std::isfinite(hue) && 0 <= hue && hue < 360 &&
           std::isfinite(saturation) && 0 <= saturation && saturation <= 1 &&
           0 <= proximity && proximity <= 255;
}
inline Color classify(double hue, double saturation, int proximity, const Config& config) {
    if (!validReading(hue, saturation, proximity) || proximity < config.minimumColorProximity) return Color::Unknown;
    auto in = [hue, saturation](Band band, double minimumSaturation) {
        return saturation >= minimumSaturation &&
               std::abs(std::remainder(hue - band.centerDeg, 360.)) <= band.halfWidthDeg;
    };
    if (in(config.red, config.redMinimumSaturation)) return Color::Red;
    if (in(config.blue, config.blueMinimumSaturation)) return Color::Blue;
    if (in(config.yellow, config.yellowMinimumSaturation)) return Color::Yellow;
    return Color::Unknown;
}

// No motor access. Out-of-range or invalid feedback stops the motor; two
// fresh qualifying samples can start it again without a cooldown.
class Controller {
  public:
    explicit Controller(Config config = {}, unsigned matchSamples = 1)
        : config_(config), matchSamples_(std::max(1u, matchSamples)) {}
    int update(bool allowed, Color target, bool healthy, bool fresh, Color observed, bool nearby) {
        if (!allowed || (target != Color::Red && target != Color::Blue)) {
            reset(target);
            return 0;
        }
        if (target != target_) reset(target);
        if (!healthy) {
            reset(target);
            phase_ = Phase::SensorFault;
            return 0;
        }
        if (!nearby) {
            reset(target);
            phase_ = Phase::Waiting;
            return 0;
        }
        if (phase_ == Phase::Idle || phase_ == Phase::SensorFault) phase_ = Phase::Waiting;
        if (fresh) {
            if (observed == target_) {
                if (matches_ < matchSamples_) ++matches_;
                if (matches_ == matchSamples_) phase_ = Phase::Matched;
                consecutive_ = 0;
                return 0;
            }
            matches_ = 0;
            if (phase_ != Phase::Seeking) {
                phase_ = Phase::Waiting;
                if (observed == Color::Unknown) consecutive_ = 0;
                else consecutive_ = observed == previous_ ? consecutive_ + 1 : 1;
                previous_ = observed;
                if (consecutive_ >= 2) phase_ = Phase::Seeking;
            }
        }
        return phase_ == Phase::Seeking && matches_ == 0 ? -std::clamp(config_.voltageMv, 0, 12000) : 0;
    }
    Phase phase() const { return phase_; }
  private:
    void reset(Color target) {
        target_ = target;
        phase_ = Phase::Idle;
        previous_ = Color::Unknown;
        consecutive_ = 0;
        matches_ = 0;
    }
    Config config_;
    unsigned matchSamples_;
    Color target_ = Color::Unknown, previous_ = Color::Unknown;
    Phase phase_ = Phase::Idle;
    unsigned consecutive_ = 0;
    unsigned matches_ = 0;
};
} // namespace toggle_color
