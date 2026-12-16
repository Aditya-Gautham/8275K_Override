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
struct ReturnHome {
    cascade_home::State value;
    cascade_home::State state() const { return value; }
} returnHome, autonomousLower;
bool returnCoastActive = false;
std::array<uint32_t, 3> commandWriteUs{};
std::array<bool, 3> commandWriteOk{};
std::array<pros::MotorBrake, 3> previousBrakeModes {
    pros::MotorBrake::hold, pros::MotorBrake::hold, pros::MotorBrake::hold};

// ACTUAL_APPLY_IMPLEMENTATION

int main() {
    cascade_manual::State stopped, moving;
    moving.commandMv = {-2000, -2000, 2000};
    apply(stopped);
    for (const auto& motor : motors) {
        assert(motor.mode == pros::MotorBrake::hold && motor.modeWrites == 0);
    }
    returnHome.value.phase = cascade_home::Phase::Running;
    apply(moving);
    apply(stopped); // Driver Y stays in HOLD, also during zero-output damping.
    for (const auto& motor : motors) assert(motor.modeAtOutput == pros::MotorBrake::hold);
    returnHome.value.phase = cascade_home::Phase::Completed;
    // Every scoring return exit restores the snapshot before zero-output braking.
    for (const auto exit : {cascade_home::Phase::Completed, cascade_home::Phase::Overshot,
                           cascade_home::Phase::Cancelled, cascade_home::Phase::TimedOut,
                           cascade_home::Phase::SensorFault}) {
        autonomousLower.value.phase = cascade_home::Phase::Running;
        apply(moving);
        for (const auto& motor : motors) assert(motor.modeAtOutput == pros::MotorBrake::coast);
        const auto writes = motors[0].modeWrites;
        const auto reads = motors[0].modeReads;
        apply(stopped); // PID zero during active return still uses COAST.
        assert(motors[0].modeAtOutput == pros::MotorBrake::coast);
        assert(motors[0].modeWrites == writes && motors[0].modeReads == reads);
        autonomousLower.value.phase = exit;
        apply(stopped);
        assert(!returnCoastActive);
        for (const auto& motor : motors) {
            assert(motor.modeAtOutput == pros::MotorBrake::hold && motor.voltage == 0);
        }
    }
    // Preserve each actual prior mode, not just a hardcoded HOLD restoration.
    const std::array<pros::MotorBrake, 3> originals {
        pros::MotorBrake::brake, pros::MotorBrake::coast, pros::MotorBrake::hold};
    for (unsigned i = 0; i < 3; ++i) motors[i].mode = originals[i];
    autonomousLower.value.phase = cascade_home::Phase::Running;
    apply(moving);
    autonomousLower.value.phase = cascade_home::Phase::Cancelled;
    apply(moving); // Manual/auton takeover: previous modes restored BEFORE motor output.
    for (unsigned i = 0; i < 3; ++i) assert(motors[i].modeAtOutput == originals[i]);
    const auto writes = motors[0].modeWrites;
    apply(moving); // Ordinary manual/auton updates never switch modes.
    assert(motors[0].modeWrites == writes);

    // Missing motor read retains last known mode, never restoring INVALID.
    motors[0].mode = pros::MotorBrake::invalid;
    autonomousLower.value.phase = cascade_home::Phase::Running;
    apply(moving);
    autonomousLower.value.phase = cascade_home::Phase::SensorFault;
    apply(stopped);
    assert(motors[0].mode == originals[0]);
    std::puts("Driver Y HOLD and scoring COAST: all exits, zero commands, per-motor restore: PASS");
}
