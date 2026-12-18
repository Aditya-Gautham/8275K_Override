#pragma once
#include <cstdint>
#include <limits>
#define TIMEOUT_MAX UINT32_MAX
#define PROS_ERR INT32_MAX
namespace pros {
// Single-threaded test: the fixture calls the real odom update once per sample.
struct Task { template<class F> explicit Task(F) {} };
struct Mutex { void take(unsigned) {} void give() {} };
inline void delay(unsigned) {}
struct Imu {
    double degrees = 0;
    double get_rotation() const { return degrees; }
};
}
