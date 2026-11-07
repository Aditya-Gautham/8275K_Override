#pragma once
#include "lemlib/chassis/chassis.hpp"
#include "pros/distance.hpp"
extern lemlib::Chassis chassis;
namespace robot {
bool navigationReady();
pros::Distance* distanceSensor(int index);
}
