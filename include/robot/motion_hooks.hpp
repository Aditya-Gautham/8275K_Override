#pragma once
#include <atomic>
#include <cstdint>

namespace motiontest {
/**
 * One-shot action fired in the middle of a drive motion, e.g. clamp the claw
 * before the approach finishes. Arm it right before the move:
 *
 *   motiontest::whenWithin(3, [] { manualClaw.close(); });
 *   chassis.moveToPoint(19.25, 22.25, 1500, {.forwards = false, .minSpeed = 5, .earlyExitRange = 2});
 *
 * moveToPoint / moveToPose call reportRemaining(distance to target) every
 * 10 ms loop; the first time that distance is <= `inches` the action runs on
 * the motion worker and the hook clears. The hook also clears when the motion
 * ends (fired or not) and at the start of every routine, so it never leaks
 * into a later motion. Only the most recent whenWithin() counts. The action
 * must be a capture-less lambda or plain function; keep it quick (claw,
 * cascade start request), never a blocking motion.
 */
using HookAction = void (*)();
inline std::atomic<HookAction> hookAction {nullptr};
inline std::atomic<float> hookWithinIn {-1};

inline void whenWithin(float inches, HookAction action) {
    hookWithinIn.store(inches);
    hookAction.store(action);
}
inline void clearHook() {
    hookAction.store(nullptr);
    hookWithinIn.store(-1);
}
/** Called by the move loops with the live distance to the target. */
inline void reportRemaining(float inches) {
    const HookAction action = hookAction.load();
    if (action == nullptr || !(inches <= hookWithinIn.load())) return;
    clearHook();
    action();
}

/**
 * Timed one-shot actions: claw, toggle pistons or a cascade request that
 * should happen a fixed time after a motion STARTS, while the route is still
 * blocked inside that motion. Arm them right before the move:
 *
 *   motiontest::after(200, [] { manualClaw.open(); });        // 200 ms into the next move
 *   motiontest::after(450, [] { togglePistons.deploy(); });
 *   chassis.moveToPoint(18, -2, 400, {.forwards = false, .minSpeed = 65});
 *
 * The runner's output task services them every 5 ms while autonomous is
 * enabled, so they fire during turns and swings too, not only point moves.
 * All pending actions are dropped at the start and end of every routine and
 * whenever driver control takes over, so nothing fires late into driver.
 * Up to 8 may be pending at once; after() returns false when all are used.
 */
constexpr int TIMED_SLOTS = 8;
struct TimedAction {
    std::atomic<uint32_t> dueMs {0};
    std::atomic<HookAction> action {nullptr};
};
inline TimedAction timedActions[TIMED_SLOTS];

inline bool armAfter(uint32_t dueMs, HookAction action) {
    if (action == nullptr) return false;
    for (auto& slot : timedActions) {
        if (slot.action.load() != nullptr) continue;
        slot.dueMs.store(dueMs); // due first, action last: the servicer reads action first
        slot.action.store(action);
        return true;
    }
    return false;
}
inline void clearTimed() {
    for (auto& slot : timedActions) { slot.action.store(nullptr); slot.dueMs.store(0); }
}
/** Fire every action whose time has come; returns how many fired. */
inline int serviceTimed(uint32_t nowMs) {
    int fired = 0;
    for (auto& slot : timedActions) {
        const HookAction action = slot.action.load();
        if (action == nullptr || int32_t(nowMs - slot.dueMs.load()) < 0) continue;
        slot.action.store(nullptr); slot.dueMs.store(0);
        action(); ++fired;
    }
    return fired;
}
} // namespace motiontest
