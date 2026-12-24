#include <cassert>
#include <cmath>
#include "robot/navigation_gate.hpp"
#include "subsystems/cascade_config.hpp"

int main() {
    assert((cfg::LEFT_MOTOR_PORTS == std::array<std::int8_t, 3>{-14, -16, -17}));
    assert((cfg::RIGHT_MOTOR_PORTS == std::array<std::int8_t, 3>{11, 13, 15}));
    assert(cfg::IMU_PORT == 9 && cfg::VERTICAL_POD_PORT == -12 && cfg::HORIZONTAL_POD_PORT == 18);
    assert(cfg::LEFT_TRACKING_MOTOR_PORTS[0] == -14 && cfg::LEFT_TRACKING_MOTOR_PORTS[1] == -17);
    assert(cfg::RIGHT_TRACKING_MOTOR_PORTS[0] == 11 && cfg::RIGHT_TRACKING_MOTOR_PORTS[1] == 15);
    assert(cfg::VERTICAL_POD_OFFSET == 0.375f && cfg::VERTICAL_POD_Y == -1.875f);
    assert(cfg::HORIZONTAL_POD_OFFSET == 5.0f);
    assert(robot::odometryConfigured() && !robot::wallResetsConfigured()); // general wall map still disabled
    assert(cfg::DRIVE_SCHEME == cfg::DriveScheme::SPLIT_ARCADE);
    assert(robot::odometryInputsConfigured() && robot::odometryCalibrationConfigured());
    assert(cfg::ODOMETRY_GEOMETRY_VALIDATED && cfg::ODOMETRY_CALIBRATION_ENABLED);
    assert(!cfg::WALL_GEOMETRY_VALIDATED);
    for (int i = 0; i < cfg::DS_COUNT; ++i)
        assert(cfg::DISTANCE_SENSORS[i].port == (i == cfg::DS_RIGHT ? 5 : i == cfg::DS_BACK ? 10 :
                                                i == cfg::DS_FRONT ? 1 : 0));
    assert(cfg::DISTANCE_SENSORS[cfg::DS_FRONT].y == 3.0f);
    assert(drive_bringup::pending::radioPort == 8);
    assert(robot::subsystems::cascade_config::validPorts());
    assert(robot::subsystems::cascade_config::rotationPort == 6);
    assert((robot::subsystems::cascade_config::initialReversals == std::array<bool, 3>{false, true, true}));
    assert(robot::subsystems::cascade_config::encoderConfig.inchesPerExternalRevolution > 0);
    assert(robot::subsystems::cascade_config::encoderConfig.bottomHeightIn == 6.0);
    assert(robot::subsystems::cascade_config::motorPorts[2] == 20 && robot::subsystems::cascade_config::cartridgeRpm[2] == 200);
    assert(robot::subsystems::cascade_config::switchReturnConfig.downMv == 11000);
    assert(robot::subsystems::cascade_config::switchReturnConfig.seatMv == 8000 && robot::subsystems::cascade_config::switchReturnConfig.seatMs == 200);
    assert(robot::subsystems::cascade_config::bottomSwitchPort == 'H' && robot::subsystems::cascade_config::bottomSwitchPressedHigh);
    assert(robot::subsystems::active_toggle_config::opticalPort == 7);
    assert(robot::subsystems::cascade_config::encoderConfig.externalSign == 1);
}
