#pragma once
#include <atomic>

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
} // namespace motiontest
