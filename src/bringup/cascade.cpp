#include "bringup/cascade.hpp"
#include "bringup/cascade_config.hpp"

#include <cstdio>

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
cascade_estimation::Estimator estimator(encoderConfig);
Diagnostics diagnostics;
struct Capture { std::uint32_t id = 0, timestampMs = 0; Diagnostics value; };
std::array<Capture, 8> captures;
unsigned head = 0, count = 0;
std::uint32_t nextCapture = 0;

void apply(const cascade_manual::State& state) {
    for (unsigned i = 0; i < 3; ++i) motors[i].move_voltage(state.commandMv[i]);
}

void sample() {
    cascade_estimation::Inputs input;
    input.externalConnected = rotation.is_installed();
    if (input.externalConnected) {
        const auto position = rotation.get_position(); // continuous centidegrees, not wrapped angle
        input.externalValid = position != PROS_ERR;
        if (input.externalValid) input.externalDegrees = position / 100.0;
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

void captureTask() {
    bool headerNeeded = true;
    while (true) {
        Capture snapshot;
        mutex.take(TIMEOUT_MAX);
        const bool available = count != 0;
        if (available) {
            snapshot = captures[head];
            head = (head + 1) % captures.size();
            --count;
        }
        mutex.give();
        if (available) {
            if (headerNeeded) {
                std::printf("CASCADE_TEST_HEADER,id,time_ms,encoder_time_ms,mode,"
                    "p11_reversed,p12_reversed,p21_reversed,p11_command_mv,p12_command_mv,p21_command_mv,"
                    "p10_raw_deg,p10_relative_deg,output_relative_deg,p10_connected,p10_raw_valid,"
                    "reference_status,reference_valid,p11_connected,p12_connected,p21_connected,"
                    "height_calibrated,dropped_captures\n");
                headerNeeded = false;
            }
            const auto& d = snapshot.value;
            const auto& c = d.control;
            std::printf("CASCADE_TEST,%lu,%lu,%lu,ALL_THREE,%d,%d,%d,%d,%d,%d,%.3f,%.3f,%.3f,"
                        "%d,%d,%s,%d,%d,%d,%d,0,%lu\n",
                static_cast<unsigned long>(snapshot.id), static_cast<unsigned long>(snapshot.timestampMs),
                static_cast<unsigned long>(d.encoder.timestampMs),
                c.reversed[0], c.reversed[1], c.reversed[2], c.commandMv[0], c.commandMv[1], c.commandMv[2],
                d.rawInputDegrees, d.encoder.externalDegrees, d.relativeOutputDegrees,
                d.encoder.externalConnected, d.rawInputValid, referenceName(d.encoder.reference),
                d.encoder.referenceValid, d.motorConnected[0], d.motorConnected[1], d.motorConnected[2],
                static_cast<unsigned long>(d.droppedCaptures));
            std::fflush(stdout); // cable I/O never holds the control/estimator mutex
        }
        pros::delay(40);
    }
}
} // namespace

void initialize() {
    static bool initialized = false;
    if (initialized) return;
    initialized = true;
    for (auto& motor : motors) motor.set_brake_mode(pros::MotorBrake::coast);
    stop();
    estimator.initializeAtBottom(); // software reference only; no device encoder reset
    sample();
    static pros::Task sampler(sampleTask, "lift-sample");
    static pros::Task logger(captureTask, "lift-capture");
}

void updateDriverInputs(const cascade_manual::DriverInputs& inputs) {
    mutex.take(TIMEOUT_MAX);
    auto gated = inputs;
    gated.enabled = inputs.enabled && !pros::competition::is_disabled() && !pros::competition::is_autonomous();
    const bool capture = control.update(gated);
    diagnostics.control = control.state();
    apply(diagnostics.control);
    if (capture) {
        const auto id = ++nextCapture;
        if (count < captures.size()) {
            captures[(head + count) % captures.size()] = {id, pros::millis(), diagnostics};
            ++count;
        } else ++diagnostics.droppedCaptures;
    }
    mutex.give();
}

void stop() {
    mutex.take(TIMEOUT_MAX);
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
