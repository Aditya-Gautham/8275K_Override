// Python inserts the real request functions; no robot I/O or sampler runs here.
#include <atomic>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>
#include <functional>
#include "cascade/breakaway.hpp"
#include "subsystems/cascade_types.hpp"
#include "subsystems/cascade_config.hpp"

namespace pros { uint32_t clockNow = 1234; uint32_t millis() { return clockNow; } }
namespace robot { bool fieldAutonomousEnabled() { return false; } }
namespace fixture {
using namespace robot::subsystems::cascade_config;
using robot::subsystems::HeightMoveOptions;
bool enabled = true;
bool autonomousEnabled() { return enabled; }
std::atomic<unsigned> heightEpoch{1}, requestedHeightEpoch{0};
std::atomic<bool> heightPending{false}, heightStartRejected{false};
std::atomic<float> requestedHeight{0};
std::atomic<uint32_t> requestedTimeout{0}, requestedStarted{0};
std::atomic<int> requestedMinVoltageMv{0}, requestedMaxVoltageMv{12000};
std::atomic<cascade_home::Phase> heightPhase{cascade_home::Phase::Idle};
enum class HeightKind { RaisePid, ReturnToBottom, Breakaway, LowerPid };
std::atomic<HeightKind> requestedKind{HeightKind::RaisePid};
struct RequestMutex {
    bool available = true, held = false;
    std::function<void()> onTake;
    bool take(unsigned timeout) {
        assert(timeout == 10 && !held);
        if (!available) return false;
        held = true;
        if (onTake) onTake();
        return true;
    }
    void give() { assert(held); held = false; }
} heightRequestMutex;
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

bool startHeightRequest(double height, uint32_t timeout, int minMv, int maxMv,
                        HeightKind kind = HeightKind::RaisePid);
bool moveToHeight(double height, uint32_t timeout = 10000, HeightMoveOptions options = {});
bool lowerToHeight(double height, uint32_t timeout = 10000, HeightMoveOptions options = {});
bool returnToBottom(uint32_t timeout = 5000);
// ACTUAL_REQUEST_IMPLEMENTATION
} // namespace fixture

int main() {
    using namespace fixture;
    assert(moveToHeight(12)); // One-argument/default-timeout call.
    assert(requestedTimeout == 10000);
    assert(requestedMinVoltageMv == 0 && requestedMaxVoltageMv == 12000);
    endRequest();
    assert(moveToHeight(12, 1500));
    assert(requestedTimeout == 1500);
    endRequest();
    assert(returnToBottom());
    assert(requestedKind == HeightKind::ReturnToBottom && requestedHeight == bottomHeightIn);
    assert(requestedTimeout == switchReturnConfig.timeoutMs);
    endRequest();
    // lowerToHeight: its own kind on the same publish path, same defaults and limit checks.
    assert(lowerToHeight(9.5));
    assert(requestedKind == HeightKind::LowerPid && requestedHeight == 9.5f && requestedTimeout == 10000);
    assert(requestedMinVoltageMv == 0 && requestedMaxVoltageMv == 12000);
    endRequest();
    assert(lowerToHeight(9, 1200, {.minVoltage = 1, .maxVoltage = 5}));
    assert(requestedKind == HeightKind::LowerPid && requestedTimeout == 1200);
    assert(requestedMinVoltageMv == 1000 && requestedMaxVoltageMv == 5000);
    endRequest();
    assert(!lowerToHeight(9, 1200, {.minVoltage = 6, .maxVoltage = 5})); // invalid limits are rejected
    assert(moveToHeight(12) && requestedKind == HeightKind::RaisePid); // the next raise is a raise again
    assert(requestedMinVoltageMv == 0 && requestedMaxVoltageMv == 12000);
    endRequest();

    HeightMoveOptions options{.minVoltage = 2, .maxVoltage = 6};
    assert(moveToHeight(12, 1500, options));
    options.minVoltage = 9; options.maxVoltage = 10; // Caller changes do not mutate the pending request.
    assert(requestedMinVoltageMv == 2000 && requestedMaxVoltageMv == 6000);
    assert(requestedHeight == 12 && requestedTimeout == 1500);
    assert(heightPending && requestedHeightEpoch == heightEpoch && requestedStarted == 1234);
    // A valid new target replaces the WHOLE pending snapshot, then a running one.
    const auto firstToken = requestedHeightEpoch.load();
    pros::clockNow = 1300;
    assert(moveToHeight(25, 2000, {.minVoltage = 3, .maxVoltage = 4}));
    assert(requestedHeight == 25 && requestedMinVoltageMv == 3000 && requestedMaxVoltageMv == 4000);
    assert(requestedTimeout == 2000 && requestedStarted == 1300 && requestedHeightEpoch != firstToken);
    heightPending.store(false); // Simulate consumer accepting it: phase still Running.
    const auto secondToken = requestedHeightEpoch.load();
    pros::clockNow = 1400;
    assert(moveToHeight(12, 1500, {.minVoltage = 2, .maxVoltage = 6}));
    assert(requestedHeight == 12 && requestedMaxVoltageMv == 6000);
    assert(requestedTimeout == 1500 && requestedStarted == 1400 && requestedHeightEpoch != secondToken);
    assert(heightPending && !heightStartRejected && !heightRequestMutex.held);

    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    const auto validToken = heightEpoch.load();
    for (const auto invalid : {HeightMoveOptions{-1, 6}, HeightMoveOptions{7, 6},
                               HeightMoveOptions{0, 13}, HeightMoveOptions{0, -1},
                               HeightMoveOptions{nan, 6}, HeightMoveOptions{0, nan},
                               HeightMoveOptions{inf, 6}, HeightMoveOptions{0, inf}}) {
        assert(!moveToHeight(99, 1000, invalid));
        assert(heightStartRejected && requestedHeight == 12);
        assert(requestedMinVoltageMv == 2000 && requestedMaxVoltageMv == 6000);
        assert(heightEpoch == validToken && requestedHeightEpoch == validToken);
    }
    // Infrastructure/mode failure must not corrupt the current request.
    heightRequestMutex.available = false;
    assert(!moveToHeight(99));
    assert(requestedHeight == 12 && heightEpoch == validToken);
    heightRequestMutex.available = true;
    heightRequestMutex.onTake = [] { ++heightEpoch; }; // A concurrent stop wins.
    assert(!moveToHeight(99));
    assert(!heightRequestMutex.held && requestedHeightEpoch == validToken);
    heightRequestMutex.onTake = [] { enabled = false; };
    assert(!moveToHeight(99));
    assert(!heightRequestMutex.held && requestedHeight == 12);
    heightRequestMutex.onTake = {}; enabled = true;
    endRequest();
    assert(!moveToHeight(nan, 1500, HeightMoveOptions{}));
    assert(!moveToHeight(12, 0, HeightMoveOptions{}));
    assert(!moveToHeight(12, 10001, HeightMoveOptions{}));
    enabled = false;
    assert(!moveToHeight(12, 1500, {.minVoltage = 2, .maxVoltage = 6}));
    enabled = true;
    assert(moveToHeight(12, 1500, {.minVoltage = 2.1234, .maxVoltage = 6.7896}));
    assert(requestedMinVoltageMv == 2123 && requestedMaxVoltageMv == 6790);
    endRequest();
    assert(moveToHeight(12)); // No limits leak into the next default request.
    assert(requestedMinVoltageMv == 0 && requestedMaxVoltageMv == 12000);
    endRequest();
    assert(moveToHeight(12, 1500, {.minVoltage = 0, .maxVoltage = 0}));
    assert(requestedMinVoltageMv == 0 && requestedMaxVoltageMv == 0);
    endRequest();
    assert(moveToHeight(12, 1500, {.minVoltage = 3, .maxVoltage = 3}));
    assert(requestedMinVoltageMv == 3000 && requestedMaxVoltageMv == 3000);
    endRequest();

    assert(moveToHeight(12)); // The short name publishes without waiting.
    assert(waitCalls == 0 && heightPending && requestedTimeout == 10000);
    assert(returnToBottom());
    assert(waitCalls == 0 && heightPending && requestedKind == HeightKind::ReturnToBottom);
    endRequest();
    assert(moveToHeight(12, 1500, {.minVoltage = 2, .maxVoltage = 6}));
    assert(waitCalls == 0 && requestedMinVoltageMv == 2000 && requestedMaxVoltageMv == 6000);
    assert(waitForHeight()); // Wait is a separate, explicit call.
    assert(waitCalls == 1);
    assert(!returnToBottom(0) && waitCalls == 1);
    assert(returnToBottom());
    assert(waitCalls == 1 && heightPending);
    assert(waitForHeight() && waitCalls == 2);
    std::puts("Cascade request limits: units, validation, snapshots, defaults and explicit waits: PASS");
}
