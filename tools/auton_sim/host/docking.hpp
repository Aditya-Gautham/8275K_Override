#pragma once
#include <cmath>
#include "lemlib/pose.hpp"

namespace sim {
// An ideal guided docking fixture, NOT a robot/CAD collision solver.
// Coordinates locate the robot's odometry center in the route frame.
struct DockingStop {
    bool enabled=false, contact=false;
    double x=58.8, y=-11.3;
    static constexpr double halfWidthIn=1.0, headingToleranceDeg=15.0;

    void constrain(const lemlib::Pose& before, lemlib::Pose& after) {
        constexpr double epsilon=1e-5;
        const bool aligned=std::abs(std::remainder(after.theta,360.0))<=headingToleranceDeg;
        const bool inGuide=std::abs(before.x-x)<=halfWidthIn && std::abs(after.x-x)<=halfWidthIn;
        const bool fromField=before.y>=y-epsilon;
        const bool pushesIntoStop=after.y<before.y || (contact && after.y<=y+epsilon);
        contact=enabled && aligned && inGuide && fromField && pushesIntoStop && after.y<=y+epsilon;
        if(contact) {
            after.x=x; // Ideal lateral guide centers the robot; heading is not changed.
            after.y=y;
        }
    }
};
}
