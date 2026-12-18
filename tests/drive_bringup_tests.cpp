#include <cassert>
#include <cmath>
#include <cstdio>

#include "lemlib/chassis/chassis.hpp"
#include "robot/drive_bringup_config.hpp"

int main() {
    namespace cfg = drive_bringup;
    assert((cfg::leftPorts == std::array<std::int8_t, 3> {-14, -16, -17}));
    assert((cfg::rightPorts == std::array<std::int8_t, 3> {11, 13, 15}));
    assert(cfg::validDrivePorts());
    assert(cfg::throttleDeadband == 7 && cfg::updateMs == 10);
    assert(cfg::pending::imuPort == 9);
    assert(cfg::pending::horizontalPodPort == 18 && cfg::pending::verticalPodPort == 12);
    assert(cfg::pending::cascadeRotationPort == 6);
    assert((cfg::pending::cascadeMotorPorts == std::array<int, 3> {4, 19, 20}));
    assert((cfg::pending::cascadeCartridgeRpm == std::array<int, 3> {600, 600, 200}));

    // Exercise the real, unchanged LemLib curve implementation, not a replica.
    lemlib::ExpoDriveCurve current(cfg::curveDeadband, cfg::curveMinOutput, cfg::curveGain);
    lemlib::ExpoDriveCurve original(10, 10, 1.019);
    for (int input = -127; input <= 127; ++input) {
        assert(std::fabs(current.curve(input) - original.curve(input)) < 1e-5);
        assert(std::fabs(current.curve(input) + current.curve(-input)) < 1e-5);
        if (std::abs(input) <= 10) assert(current.curve(input) == 0);
    }
    assert(std::fabs(current.curve(127) - 127) < 1e-4);
    assert(std::fabs(current.curve(-127) + 127) < 1e-4);
    std::puts("Drive configuration and original LemLib curve: PASS");
}
