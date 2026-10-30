// Python inserts the real request functions; no robot I/O or sampler runs here.
#include <atomic>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>
#include "subsystems/cascade.hpp"

namespace pros { uint32_t millis() { return 1234; } }
namespace cascade_bringup {
bool enabled = true;
bool autonomousEnabled() { return enabled; }
std::atomic<unsigned> heightEpoch{1}, requestedHeightEpoch{0};
std::atomic<bool> heightPending{false}, heightStartRejected{false};
std::atomic<float> requestedHeight{0};
std::atomic<uint32_t> requestedTimeout{0}, requestedStarted{0};
std::atomic<int> requestedRaiseMv{0}, requestedMinVoltageMv{0}, requestedMaxVoltageMv{12000};
std::atomic<cascade_home::Phase> heightPhase{cascade_home::Phase::Idle};
int waitCalls = 0;
bool waitForHeight() {
    ++waitCalls;
    heightPending.store(false);
    heightPhase.store(cascade_home::Phase::Completed);
    return true;
}
void endRequest() {
    heightPending.store(false);
    heightPhase.store(cascade_home::Phase::Cancelled);
}

// ACTUAL_REQUEST_IMPLEMENTATION
// ACTUAL_BLOCKING_IMPLEMENTATION
} // namespace cascade_bringup

int main() {
    using namespace cascade_bringup;
    assert(startMoveToHeight(12)); // Existing one-argument/default-timeout call.
    assert(requestedTimeout == 10000 && requestedRaiseMv == 0);
    assert(requestedMinVoltageMv == 0 && requestedMaxVoltageMv == 12000);
    endRequest();
    assert(startMoveToHeight(12, 1500));
    assert(requestedTimeout == 1500);
    endRequest();
    assert(startMoveToHeight(12, 1500, 6000)); // Existing legacy millivolt override.
    assert(requestedRaiseMv == 6000);
    endRequest();
    assert(startRaiseFullSpeed(20));
    assert(requestedRaiseMv == 12000);
    assert(requestedMinVoltageMv == 0 && requestedMaxVoltageMv == 12000);
    endRequest();

    HeightMoveOptions options{.minVoltage = 2, .maxVoltage = 6};
    assert(startMoveToHeight(12, 1500, options));
    options.minVoltage = 9; options.maxVoltage = 10; // Caller changes do not mutate the pending request.
    assert(requestedMinVoltageMv == 2000 && requestedMaxVoltageMv == 6000);
    assert(requestedHeight == 12 && requestedTimeout == 1500 && requestedRaiseMv == 0);
    assert(heightPending && requestedHeightEpoch == heightEpoch && requestedStarted == 1234);
    // A busy request cannot replace any part of that snapshot.
    assert(!startMoveToHeight(25, 2000, {.minVoltage = 3, .maxVoltage = 4}));
    assert(requestedHeight == 12 && requestedMinVoltageMv == 2000 && requestedMaxVoltageMv == 6000);
    heightPending.store(false); // Simulate consumer accepting it: phase still Running.
    assert(!startMoveToHeight(25, 2000, {.minVoltage = 3, .maxVoltage = 4}));
    assert(requestedHeight == 12 && requestedMaxVoltageMv == 6000);

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    for (const auto invalid : {HeightMoveOptions{-1, 6}, HeightMoveOptions{7, 6},
                               HeightMoveOptions{0, 13}, HeightMoveOptions{0, -1},
                               HeightMoveOptions{nan, 6}, HeightMoveOptions{0, nan},
                               HeightMoveOptions{inf, 6}, HeightMoveOptions{0, inf}}) {
        assert(!startMoveToHeight(99, 1000, invalid));
        assert(heightStartRejected && requestedHeight == 12);
        assert(requestedMinVoltageMv == 2000 && requestedMaxVoltageMv == 6000);
    }
    endRequest();
    assert(!startMoveToHeight(12, 1500, -1));
    assert(!startMoveToHeight(12, 1500, 12001));
    assert(!startMoveToHeight(nan, 1500, HeightMoveOptions{}));
    assert(!startMoveToHeight(12, 0, HeightMoveOptions{}));
    assert(!startMoveToHeight(12, 10001, HeightMoveOptions{}));
    enabled = false;
    assert(!startMoveToHeight(12, 1500, {.minVoltage = 2, .maxVoltage = 6}));
    enabled = true;
    assert(startMoveToHeight(12, 1500, {.minVoltage = 2.1234, .maxVoltage = 6.7896}));
    assert(requestedMinVoltageMv == 2123 && requestedMaxVoltageMv == 6790);
    endRequest();
    assert(startMoveToHeight(12)); // No limits leak into the next default/legacy request.
    assert(requestedMinVoltageMv == 0 && requestedMaxVoltageMv == 12000);
    endRequest();
    assert(startMoveToHeight(12, 1500, {.minVoltage = 0, .maxVoltage = 0}));
    assert(requestedMinVoltageMv == 0 && requestedMaxVoltageMv == 0);
    endRequest();
    assert(startMoveToHeight(12, 1500, {.minVoltage = 3, .maxVoltage = 3}));
    assert(requestedMinVoltageMv == 3000 && requestedMaxVoltageMv == 3000);
    endRequest();

    assert(moveToHeight(12, 1500, {.minVoltage = 2, .maxVoltage = 6}));
    assert(waitCalls == 1 && requestedMinVoltageMv == 2000 && requestedMaxVoltageMv == 6000);
    assert(moveToHeight(12)); // Existing blocking source call still compiles and uses defaults.
    assert(waitCalls == 2 && requestedMinVoltageMv == 0 && requestedMaxVoltageMv == 12000);
    assert(!moveToHeight(12, 1500, {.minVoltage = 8, .maxVoltage = 6}));
    assert(waitCalls == 2); // A rejected request must not wait on a previous request.
    std::puts("Cascade request limits: overloads, units, validation, snapshot, defaults and blocking: PASS");
}
