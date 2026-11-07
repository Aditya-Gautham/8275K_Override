#pragma once
#include <cstdint>
namespace sim { extern unsigned now; void advance(unsigned ms); }
namespace pros {
inline std::uint32_t millis() { return sim::now; }
inline void delay(unsigned ms) { sim::advance(ms); }
namespace competition {
inline int get_status() { return 1; }
inline bool is_autonomous() { return true; }
inline bool is_disabled() { return false; }
}
}
