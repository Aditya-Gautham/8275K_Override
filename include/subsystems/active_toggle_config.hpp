#pragma once

#include <cstdint>
#include "cascade/toggle_color.hpp"

namespace robot::subsystems::active_toggle_config {
inline constexpr int opticalPort = 7; // 0 disables the sensor and automatic motion.
inline constexpr toggle_color::Config color {};
inline constexpr uint32_t sampleMs = 30;
inline constexpr unsigned autonMatchSamples = 2;
} // namespace robot::subsystems::active_toggle_config
