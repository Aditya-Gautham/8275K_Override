#pragma once
#include <array>
#include <cstdint>
#include <limits>

namespace setup_recorder {
// AWP-side reference spot: same X as the slot-8 tool, Y -7.25, nose facing -Y.
inline constexpr double referenceX = -6.25, referenceY = -7.25, referenceHeading = 180;
inline constexpr int backDistancePort = 15; // Recorder-local hardware update; parent config remains untouched.
inline constexpr double unknown = std::numeric_limits<double>::quiet_NaN();
struct Range {
    int mm = 0;
    bool connected = false, valid = false;
};
struct Snapshot {
    uint32_t timestampMs = 0;
    double x = unknown, y = unknown, heading = unknown;
    double imuRaw = unknown, imuStartRaw = unknown;
    double verticalDegrees = unknown, horizontalDegrees = unknown;
    bool poseValid = false;
    std::array<Range, 4> ranges {};
    double dx() const { return x - referenceX; }
    double dy() const { return y - referenceY; }
    double dHeading() const { return heading - referenceHeading; }
};
// One immediate capture per run. No readiness, touch-edge or sensor-validity gate.
class Capture {
  public:
    void record(const Snapshot& live) {
        if (!captured_) { saved_ = live; captured_ = true; }
    }
    bool captured() const { return captured_; }
    const Snapshot& saved() const { return saved_; }
  private:
    bool captured_ = false;
    Snapshot saved_;
};
} // namespace setup_recorder
