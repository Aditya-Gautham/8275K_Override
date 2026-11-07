#pragma once
#include <cstdint>
namespace fixture { extern std::uint32_t now; }
namespace pros { inline void delay(std::uint32_t ms) { fixture::now+=ms; } }
