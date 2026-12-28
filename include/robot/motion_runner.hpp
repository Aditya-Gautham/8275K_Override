#pragma once
#include "robot/motion_types.hpp"
#include "robot/motion_hooks.hpp"

namespace motiontest {
// Passive tasks only; initialization cannot launch a motion.
void initialize();
// True means an accepted run is idle with zero-output acknowledgement, NOT
// that every motion reached tolerance. Outcomes remain in RESULTS/telemetry.
// False: rejected request, cancellation/mode change or unsafe stop/ownership.
bool runSequence(const char* name, Pose seed, const MotionRequest* steps, int count,
                 TimeoutPolicy timeoutPolicy = TimeoutPolicy::Continue);
// Run a readable, direct-call autonomous function on the same persistent owner.
// The function seeds its pose explicitly; seed is retained as evidence metadata.
bool runAuton(const char* name, Pose seed, void (*routine)());
// Lifted wheels only; enabled competition autonomous, no odometry or motion PID.
bool runDriveMotorBench();
bool directScriptCall(); // Hooks intercept Point/Turn only in that worker context.
void runScriptMotion(MotionRequest request);
// One-shot outgoing handoff for the next Point/Turn call, only in this worker.
// Call immediately before that motion. Do not chain into a blocking wait or
// stationary pickup/score action; brief nonblocking lift requests are allowed.
void chainNextMotion();
// Direct-call routes run on their own task. By default every chassis motion
// call returns when the motion ends. asyncMotions(true) at the top of a route
// makes motion calls return immediately (LemLib style): the code after a move
// runs while it drives, the next motion waits for the previous one, and
// chassis.waitUntil(dist) / waitUntilDone() wait as usual. Reset every run.
void asyncMotions(bool enabled);
bool waitForScriptMotions(); // route task: wait until no motion is pending/executing
bool stopped(); // Worker-owned zero-output acknowledgement, independent of tolerance success.
MotionResult runMotion(const MotionRequest& request); // worker-owned execution
void cancel();
bool prepareDriver();
void driverArcade(int throttle, int turn);
Results results();
// Hooks used by instrumented Point, Turn and Pose implementations. No serial IO.
bool allowed();
bool writeOutput(float left, float right, float positionError, float headingError);
void finish(Exit reason);
void stopOutput();
/** Run `action` delayMs from now, during whatever motion is running (see motion_hooks.hpp). */
bool after(uint32_t delayMs, HookAction action);
void finishMotionOutput(); // Early-exit handoff if explicitly armed; otherwise acknowledged zero.
}
