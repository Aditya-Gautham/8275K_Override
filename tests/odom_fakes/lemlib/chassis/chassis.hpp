#pragma once
#include "pros/rtos.hpp"
#include "lemlib/chassis/trackingWheel.hpp"
namespace lemlib {
enum class AngularDirection { CW_CLOCKWISE, CCW_COUNTERCLOCKWISE, AUTO };
struct OdomSensors {
    TrackingWheel *vertical1, *vertical2, *horizontal1, *horizontal2;
    pros::Imu* imu;
    void *left, *right, *front;
};
struct Drivetrain { Drivetrain(void*, void*, float, float, float, float) {} };
}
