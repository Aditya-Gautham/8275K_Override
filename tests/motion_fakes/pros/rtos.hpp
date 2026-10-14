#pragma once
#include <cstdint>
namespace fixture { extern unsigned now; void tick(unsigned); }
namespace pros {
inline std::uint32_t millis() { return fixture::now; }
inline void delay(unsigned ms) { fixture::tick(ms); }
namespace competition { inline int get_status() { return 0; } }
}
