#pragma once
#include "robot/motion_types.hpp"

namespace motionlog {
struct Sample {
    unsigned ms = 0, seq = 0, step = 0, competition = 0, valid = 0, dtMs = 0;
    motiontest::Pose pose{}, target{};
    float imu = NAN, vertical = NAN, horizontal = NAN;
    float positionError = NAN, headingError = NAN, left = 0, right = 0;
    int selector = 0, timeoutMs = 0;
};
struct Motors {
    unsigned ms = 0, valid = 0;
    float velocity[6]{}, voltage[6]{}, current[6]{}, temperature[6]{};
    float battery = NAN;
};
void initialize();
unsigned begin(const char* name, motiontest::Pose seed,
                    const motiontest::MotionRequest* steps, int count);
void sample(unsigned run, const Sample& value);
void motors(unsigned run, const Motors& value);
void result(unsigned run, int index, const motiontest::MotionResult& value);
void end(unsigned run);
void overrun(unsigned run);
}
