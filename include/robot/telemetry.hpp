#pragma once
#include <cmath>
// Compatibility for inactive team routes. Active evidence logging is defined in
// robot/motion_log.hpp and tools/collect_motion_tests.py. These hooks are no-ops.
namespace tlm {
void begin(const char* routineName);
void step(const char* label);
void target(float x, float y, float thetaDeg);
void end();
}
