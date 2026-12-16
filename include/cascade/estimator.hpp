#pragma once

#include <array>
#include <cstdint>
#include <limits>

namespace cascade_estimation {

inline constexpr double unavailable = std::numeric_limits<double>::quiet_NaN();

struct Config {
    double externalSign = 1;
    double inchesPerExternalRevolution = 0; // 0: mechanical conversion not supplied
    double bottomHeightIn = unavailable; // carriage measurement point above floor
    // Generous provisional discontinuity guard, not a measured mechanism speed.
    double maxExternalDegreesPerSecond = 36000;
    double slackDegrees = 0; // shaft play between upward/downward engagement
    bool allowNegativeExtension = false; // debug: retain signed below-reference travel
    double extensionCompensationIn = 0; // full offset of the calibrated upper line
    double compensationTransitionDegrees = 0; // blend the offset in over this travel, with no flat spot
    double compensationReductionIn = 0; // give back at most this much of the offset
    double compensationReductionFullDegrees = 0; // zero at startup, full reduction by this angle
};

struct Inputs {
    uint32_t timestampMs = 0;
    double externalDegrees = unavailable; // continuous position, never wrapped angle
    bool externalConnected = false;
    bool externalValid = false;
    bool portConflict = false;
};

enum class ReferenceStatus { Pending, Ready, Lost };

struct CascadeState {
    uint32_t timestampMs = 0;
    uint32_t lastValidExtensionMs = 0;
    double extensionIn = unavailable;
    double heightIn = unavailable;
    double lastValidExtensionIn = unavailable;
    double speedIps = unavailable;
    double externalDegrees = unavailable;
    ReferenceStatus reference = ReferenceStatus::Pending;
    bool referenceValid = false;
    bool geometryValid = false;
    bool extensionValid = false;
    bool heightValid = false;
    bool speedValid = false;
    bool externalConnected = false;
    bool portConflict = false;
    bool discontinuity = false;
};

// Pure calculation. No PROS dependency or actuator interface.
class Estimator {
  public:
    explicit Estimator(Config config = {}) : config_(config) {}
    void initializeAtBottom();
    void update(const Inputs& inputs);
    CascadeState state() const { return state_; }

  private:
    struct Sample { uint32_t time; double extension; };
    Config config_;
    CascadeState state_;
    double externalZero_ = 0;
    double previousExternal_ = 0;
    double slackPosition_ = 0; // [0, slackDegrees], startup assumes upward slack untaken
    double effectiveDegrees_ = 0; // signed travel after slack, even if the displayed extension clamps
    uint32_t previousTime_ = 0;
    bool havePrevious_ = false;
    std::array<Sample, 16> window_ {};
    int samples_ = 0;
    void loseReference();
};

} // namespace cascade_estimation
