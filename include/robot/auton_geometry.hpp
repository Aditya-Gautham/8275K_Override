#pragma once
#include "robot/motion_types.hpp"

// Autonomous target conversion only. Never changes the odometry origin.
// Frame: +X right, +Y forward, heading zero +Y and clockwise positive.
namespace auton_geometry {
inline constexpr float clawForwardIn = -9.0f, clawRightIn = 0.0f;
inline motiontest::Pose clawPoseForRobot(motiontest::Pose center) {
    const float h = center.heading * 0.017453292519943295f;
    return {center.x + clawForwardIn * std::sin(h) + clawRightIn * std::cos(h),
            center.y + clawForwardIn * std::cos(h) - clawRightIn * std::sin(h), center.heading};
}
inline motiontest::Pose robotPoseForClaw(motiontest::Pose claw) {
    const auto offset = clawPoseForRobot({0, 0, claw.heading});
    return {claw.x - offset.x, claw.y - offset.y, claw.heading};
}
inline void reportClaw(motiontest::MotionResult& result) {
    result.clawTarget = clawPoseForRobot(result.request.target);
    result.clawEnd = clawPoseForRobot(result.end);
    result.clawError = std::hypot(result.clawTarget.x - result.clawEnd.x,
                                  result.clawTarget.y - result.clawEnd.y);
}
}
