// The Python runner inserts the real cascade.cpp apply() below. Motor I/O is fake.
#include <array>
#include <cassert>
#include <cstdio>
#include "cascade/manual_control.hpp"
#include "cascade/return_home.hpp"

namespace pros {
enum class MotorBrake { coast, brake, hold, invalid };
inline uint32_t micros() { static uint32_t now = 0; return ++now; }
}
struct FakeMotor {
    pros::MotorBrake mode = pros::MotorBrake::hold;
    pros::MotorBrake modeAtOutput = pros::MotorBrake::invalid;
    int modeReads = 0, modeWrites = 0, voltage = 0;
    pros::MotorBrake get_brake_mode() { ++modeReads; return mode; }
    void set_brake_mode(pros::MotorBrake value) { ++modeWrites; mode = value; }
    int brake() { voltage = 0; modeAtOutput = mode; return 1; }
    int move_voltage(int value) { voltage = value; modeAtOutput = mode; return 1; }
};
FakeMotor motors[3];
std::array<uint32_t, 3> commandWriteUs{};
std::array<bool, 3> commandWriteOk{};

// ACTUAL_APPLY_IMPLEMENTATION

int main() {
    cascade_manual::State stopped, moving;
    for (const auto voltage : {-11000, -8000, 2400, 12000}) {
        moving.commandMv = {voltage, -voltage, -voltage}; // Same per-port signs as active hardware.
        apply(moving);
        for (unsigned i = 0; i < 3; ++i) {
            assert(motors[i].voltage == moving.commandMv[i]);
            assert(motors[i].modeAtOutput == pros::MotorBrake::hold && motors[i].modeWrites == 0);
        }
        apply(stopped);
        for (unsigned i = 0; i < 3; ++i) {
            assert(commandWriteOk[i] && motors[i].voltage == 0);
            assert(motors[i].modeAtOutput == pros::MotorBrake::hold && motors[i].modeWrites == 0);
        }
    }
    std::puts("Driver home and autonomous lift: existing HOLD mode preserved: PASS");
}
