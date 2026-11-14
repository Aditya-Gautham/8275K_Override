#pragma once
// Host-only task identity for the claw's exclusive driver ownership checks.
#include <cstdint>
#define TASK_PRIORITY_DEFAULT 8
#define TASK_STACK_DEPTH_MIN 512
#define TASK_STACK_DEPTH_DEFAULT 8192
namespace pros::c {
inline int defaultTaskStorage;
inline thread_local void* currentTask = &defaultTaskStorage;
inline void* task_get_current() { return currentTask; }
inline std::uint32_t nowMs = 0;
inline unsigned createdTasks = 0;
inline std::uint32_t millis() { return nowMs; }
inline void task_delay_until(std::uint32_t* previous, std::uint32_t delta) { *previous += delta; }
inline void* task_create(void (*)(void*), void* context, std::uint32_t, std::uint16_t, const char*) {
    ++createdTasks;
    return context; // Host tests pump serviceOutput themselves; no background thread.
}
}
