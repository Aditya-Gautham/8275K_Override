#pragma once
#include <atomic>
#include <cmath>
#include <cstdint>
#include "robot/motion_config.hpp"
#include "lemlib/pursuit.hpp"

namespace motiontest {
struct Pose { float x = 0, y = 0, heading = 0; };
enum class Kind { Point, Turn, Pose, Swing, Path };
inline bool angularOnly(Kind kind) { return kind == Kind::Turn || kind == Kind::Swing; }
inline const char* kindName(Kind kind) {
    return kind == Kind::Point ? "POINT" : kind == Kind::Turn ? "TURN" : kind == Kind::Swing ? "SWING" : kind == Kind::Path ? "PATH" : "POSE";
}
inline motion_config::Gains gainsFor(Kind kind, int selector) {
    return angularOnly(kind) ? motion_config::turn(selector) : motion_config::translation(selector);
}
enum class Exit { Pending, Running, SmallSettle, LargeSettle, EarlyExit,
                  TimedOut, Cancelled, SensorFault, ExecutionFault, Skipped };
inline const char* exitName(Exit e) {
    constexpr const char* names[]{"PENDING", "RUNNING", "SMALL_SETTLE", "LARGE_SETTLE", "EARLY_EXIT",
        "TIMEOUT", "CANCELLED", "SENSOR_FAULT", "EXECUTION_FAULT", "SKIPPED"};
    return names[static_cast<int>(e)];
}
inline bool validExit(Exit e) {
    return e == Exit::SmallSettle || e == Exit::LargeSettle || e == Exit::EarlyExit;
}
inline bool faultExit(Exit e) { return e == Exit::SensorFault || e == Exit::ExecutionFault; }
inline Exit prioritizeExit(Exit current, Exit incoming) {
    if (faultExit(current)) return current; // Preserve the first fault.
    if (current == Exit::Running || faultExit(incoming) || incoming == Exit::Cancelled) return incoming;
    return current;
}
enum class TimeoutPolicy { Abort, Continue };
inline bool continueAfter(Exit e, TimeoutPolicy policy) {
    // Continue reports a failed attempt and tries the next step only while the
    // worker's mode/sensor/output-ownership checks still permit motion.
    return validExit(e) || (policy == TimeoutPolicy::Continue && (e == Exit::TimedOut || faultExit(e)));
}
struct MotionRequest {
    int id = 0;
    char label[32] = {};
    Kind kind = Kind::Point;
    Pose target{};
    int timeoutMs = 5000, pidSelector = 0;
    float maxSpeed = 127, minSpeed = 0, earlyExitRange = 0;
    bool forwards = true, chasePoint = true, clampDistance = true;
    int direction = 0; // 0 shortest, 1 clockwise, 2 counterclockwise
    int lockedSide = 0; // Swing only: 0 left, 1 right.
    bool aimAtPoint = false, aimForwards = true; // Turn only: re-aim at target.x/y every loop (turnToPoint).
    float lead = 0.6f, horizontalDrift = 0; // Pose only; zero drift uses chassis configuration.
    bool chainToNext = false; // Explicit script opt-in; retain output only on EarlyExit.
    bool holdHeading = false; // Point only: target.heading is a captured compass heading.
    std::shared_ptr<const lemlib::pursuit::Path> path; // Owned immutable payload; not a borrowed asset buffer.
    float lookaheadIn = 10; // Path only. No stationary heading target or PID selector.
};
struct MotionResult {
    MotionRequest request{};
    Pose start{}, end{};
    Exit exit = Exit::Pending;
    unsigned startMs = 0, elapsedMs = 0;
    float positionError = NAN, headingError = NAN;
    Pose clawTarget{}, clawEnd{}; // Derived from robot center; not measured jaw feedback.
    float clawError = NAN; // Only populated for Pose requests.
    motion_config::Gains gains{}, steering{};
};
struct Results {
    char name[48] = {};
    unsigned run = 0;
    int count = 0, active = -1;
    bool running = false, handoffFault = false;
    MotionResult rows[motion_config::maxSteps]{};
};
inline bool finitePose(Pose p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.heading); }
inline bool validRequest(const MotionRequest& r) {
    return (r.kind == Kind::Point || r.kind == Kind::Turn || r.kind == Kind::Pose || r.kind == Kind::Swing || r.kind == Kind::Path) && finitePose(r.target) && r.timeoutMs > 0 && r.timeoutMs <= motion_config::maxRunMs &&
        r.pidSelector >= 0 && r.pidSelector <= (r.kind == Kind::Swing ? 0 : r.kind == Kind::Turn ? 3 : r.kind == Kind::Point ? 2 : 1) &&
        (r.kind != Kind::Swing || (r.lockedSide >= 0 && r.lockedSide <= 1)) &&
        std::isfinite(r.maxSpeed) && r.maxSpeed > 0 && r.maxSpeed <= 127 &&
        std::isfinite(r.minSpeed) && r.minSpeed >= 0 && r.minSpeed <= r.maxSpeed &&
        std::isfinite(r.earlyExitRange) && r.earlyExitRange >= 0 && r.direction >= 0 && r.direction <= 2 &&
        (!r.holdHeading || (r.kind == Kind::Point && !r.chasePoint)) &&
        (r.kind != Kind::Path || (r.path && r.path->valid() && std::isfinite(r.lookaheadIn) && r.lookaheadIn > 0 &&
         r.pidSelector == 0 && r.target.x == r.path->endpoint().x && r.target.y == r.path->endpoint().y)) &&
        (r.kind != Kind::Pose || (std::isfinite(r.lead) && r.lead >= 0 && r.lead <= 1 &&
         std::isfinite(r.horizontalDrift) && r.horizontalDrift >= 0));
}
inline float wrappedError(float target, float measured) {
    return std::remainder(target - measured, 360.0f);
}
// The callback may disappear, but the worker is persistent. Generation changes
// invalidate queued work and prevent a prior run from being resurrected.
class Generation {
    std::atomic<std::uint32_t> value{1};
public:
    std::uint32_t current() const { return value.load(); }
    std::uint32_t invalidate() { return ++value; }
    bool matches(std::uint32_t token) const { return current() == token; }
};
class Activity {
    enum State { Idle, Ready, Running };
    std::atomic<State> state{Idle};
public:
    bool load() const { return state.load() != Idle; }
    bool publish() { State expected=Idle; return state.compare_exchange_strong(expected,Ready); }
    bool take() { State expected=Ready; return state.compare_exchange_strong(expected,Running); }
    void release() { state.store(Idle); }
};
template<class F> struct ScopeExit { F f; ~ScopeExit() { f(); } };
template<class F> ScopeExit<F> onExit(F f) { return {f}; }
}
