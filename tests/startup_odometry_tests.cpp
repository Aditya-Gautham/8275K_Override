#include <cassert>
#include <cmath>
#include "lemlib/chassis/odom.hpp"
#include "robot/config.hpp"

static void expect(float x, float y, float degrees) {
    const auto pose = lemlib::getStartupPose();
    assert(std::abs(pose.x-x) < .001 && std::abs(pose.y-y) < .001);
    assert(std::abs(pose.theta-degrees) < .002);
}

int main() {
    lemlib::TrackingWheel vertical{cfg::VERTICAL_POD_OFFSET, 3};
    lemlib::TrackingWheel horizontal{cfg::HORIZONTAL_POD_OFFSET, -2};
    pros::Imu imu;
    lemlib::setSensors({&vertical,nullptr,&horizontal,nullptr,&imu,nullptr,nullptr,nullptr},
                       {nullptr,nullptr,0,0,0,0});
    lemlib::update(); // Nonzero initial sensor readings must not produce travel.
    expect(0,0,0);
    vertical.inches += 10;
    horizontal.inches -= 4; // signed horizontal travel is positive toward the left
    lemlib::update();
    expect(4,10,0);

    // Pure yaw: the two signed wheel arcs should cancel at every angle,
    // including intermediate angles where a 360-degree check can hide error.
    // Expected raw reading, independent of the configured gain under test.
    constexpr double rawTurn = 359.1295151515;
    // A wheel `offset` from the rotation center rolls -offset * angle in a pure
    // spin; use the configured offsets so the test follows config.hpp.
    const float verticalArc = cfg::VERTICAL_POD_OFFSET * float(M_PI_2);
    const float horizontalArc = cfg::HORIZONTAL_POD_OFFSET * float(M_PI_2);
    for (int step=1; step<=5; ++step) {
        vertical.inches -= verticalArc;
        horizontal.inches -= horizontalArc;
        imu.degrees = rawTurn * step / 4;
        lemlib::update();
        expect(4,10,90.f*step);
    }
    lemlib::setPose({-40,20,180}); // change only the autonomous field frame
    vertical.inches += 6;
    lemlib::update();
    expect(10,10,450);
    const auto global = lemlib::getPose();
    // Forward from the seeded 180° heading is toward negative field Y.
    assert(std::abs(global.x+40) < .001 && std::abs(global.y-14) < .001);
    assert(std::abs(global.theta-180) < .002);
    vertical.inches += verticalArc;
    horizontal.inches += horizontalArc;
    imu.degrees = rawTurn;
    lemlib::update();
    expect(10,10,360);
    for (int step=3; step>=-4; --step) {
        vertical.inches += verticalArc;
        horizontal.inches += horizontalArc;
        imu.degrees = rawTurn * step / 4;
        lemlib::update();
        expect(10,10,90.f*step);
    }
}
