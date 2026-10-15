#include "robot/telemetry.hpp"
// Legacy hooks remain link-compatible, but do not start a competing logger.
// Active labeled tests use motion_runner + motion_log. Legacy routes are blocked.
namespace tlm {
void begin(const char*) {}
void step(const char*) {}
void target(float, float, float) {}
void end() {}
}
