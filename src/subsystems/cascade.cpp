#include "subsystems/cascade.hpp"
#include "subsystems/cascade_config.hpp"

#include "pros/device.hpp"
#include "pros/error.h"
#include "pros/misc.hpp"
#include "pros/motors.hpp"
#include "pros/rotation.hpp"
#include "pros/rtos.hpp"

namespace cascade_bringup {
namespace {
// All ports stay positive. The pure controller applies independent voltage signs.
pros::Motor motors[3] {{motorPorts[0], pros::MotorGears::green},
                       {motorPorts[1], pros::MotorGears::red},
                       {motorPorts[2], pros::MotorGears::red}};
pros::Rotation rotation(rotationPort);
pros::Mutex mutex;
cascade_manual::Controller control(initialReversals);
cascade_home::Controller returnHome(returnHomeConfig);
cascade_estimation::Estimator estimator(encoderConfig);
Diagnostics diagnostics;
bool startupPositionZeroed = false; // one successful device reset per program run

void apply(const cascade_manual::State& state) {
    for (unsigned i = 0; i < 3; ++i) motors[i].move_voltage(state.commandMv[i]);
}

void sample() {
    cascade_estimation::Inputs input;
    input.externalConnected = rotation.is_installed();
    if (input.externalConnected) {
        if (!startupPositionZeroed) {
            startupPositionZeroed = rotation.reset_position() == 1;
            // Read on the next sampling tick, not from a pre-reset cached frame.
            // Until reset succeeds the bottom reference remains pending.
        } else {
            const auto position = rotation.get_position(); // continuous centidegrees, not wrapped angle
            input.externalValid = position != PROS_ERR;
            if (input.externalValid) input.externalDegrees = position / 100.0;
        }
    }
    std::array<bool, 3> connected;
    for (unsigned i = 0; i < 3; ++i)
        connected[i] = pros::Device::get_plugged_type(motorPorts[i]) == pros::DeviceType::motor;
    input.timestampMs = pros::millis();
    mutex.take(TIMEOUT_MAX);
    estimator.update(input);
    diagnostics.encoder = estimator.state();
    diagnostics.rawInputDegrees = input.externalDegrees;
    diagnostics.rawInputValid = input.externalValid;
    diagnostics.motorConnected = connected;
    diagnostics.relativeOutputDegrees = diagnostics.encoder.referenceValid ?
        diagnostics.encoder.externalDegrees / inputRevolutionsPerOutput : cascade_estimation::unavailable;
    mutex.give();
}

void sampleTask() {
    std::uint32_t wake = pros::millis();
    while (true) {
        sample();
        pros::Task::delay_until(&wake, 10);
    }
}

} // namespace

void initialize() {
    static bool initialized = false;
    if (initialized) return;
    initialized = true;
    for (auto& motor : motors) motor.set_brake_mode(pros::MotorBrake::coast);
    stop();
    estimator.initializeAtBottom(); // start fully down; sampler resets P10 once before referencing
    sample();
    static pros::Task sampler(sampleTask, "lift-sample");
}

void updateDriverInputs(const cascade_manual::DriverInputs& inputs, bool returnHomeRequest) {
    mutex.take(TIMEOUT_MAX);
    auto gated = inputs;
    gated.enabled = inputs.enabled && !pros::competition::is_disabled() && !pros::competition::is_autonomous();
    returnHome.update(pros::millis(), gated.enabled, gated.positive || gated.negative,
                      returnHomeRequest, diagnostics.encoder);
    control.update(gated);
    if (returnHome.state().active()) control.setVoltage(returnHome.state().commandMv);
    diagnostics.returnHome = returnHome.state();
    diagnostics.control = control.state();
    apply(diagnostics.control);
    mutex.give();
}

void stop() {
    mutex.take(TIMEOUT_MAX);
    returnHome.cancel();
    diagnostics.returnHome = returnHome.state();
    control.stop();
    diagnostics.control = control.state();
    apply(diagnostics.control);
    mutex.give();
}

Diagnostics status() {
    mutex.take(TIMEOUT_MAX);
    const auto value = diagnostics;
    mutex.give();
    return value;
}

const char* referenceName(cascade_estimation::ReferenceStatus reference) {
    switch (reference) {
        case cascade_estimation::ReferenceStatus::Pending: return "PENDING";
        case cascade_estimation::ReferenceStatus::Ready: return "READY";
        case cascade_estimation::ReferenceStatus::Lost: return "LOST: RESTART DOWN";
    }
    return "UNKNOWN";
}
} // namespace cascade_bringup
