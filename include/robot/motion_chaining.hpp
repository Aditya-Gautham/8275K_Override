#pragma once
#include "robot/motion_types.hpp"

namespace motiontest {
// Only an explicit, successful LemLib chaining exit may retain motor output.
inline bool chainingExit(const MotionRequest& request, Exit exit) {
    return request.chainToNext && exit == Exit::EarlyExit &&
           (request.kind == Kind::Path || (request.minSpeed > 0 &&
            (request.kind == Kind::Point || request.kind == Kind::Turn)));
}

// Access under the runner's stateLock. Not a motion queue: if the script fails
// to publish the next command promptly, the output owner commands zero.
class ChainHandoff {
    bool active_ = false;
    uint32_t started_ = 0;
public:
    static constexpr uint32_t timeoutMs = 50;
    void retain(uint32_t now) {
        if (!active_) { active_ = true; started_ = now; }
    }
    bool expired(uint32_t now) const {
        return active_ && uint32_t(now - started_) >= timeoutMs;
    }
    void clear() { active_ = false; }
};
} // namespace motiontest
