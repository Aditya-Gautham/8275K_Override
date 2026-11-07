#pragma once
// Host-only task identity for the claw's exclusive driver ownership checks.
namespace pros::c {
inline int defaultTaskStorage;
inline void* currentTask = &defaultTaskStorage;
inline void* task_get_current() { return currentTask; }
}
