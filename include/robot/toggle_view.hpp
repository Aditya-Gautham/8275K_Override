#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace toggle_view {
inline constexpr int wheelSize = 168;
inline constexpr int wheelCenter = wheelSize / 2;
inline constexpr int wheelRadius = wheelCenter - 4;
inline constexpr double pi = 3.14159265358979323846;
using Wheel = std::array<std::uint32_t, wheelSize * wheelSize>;

inline bool valid(double hueDeg, double saturation) {
    return std::isfinite(hueDeg) && hueDeg >= 0 && hueDeg < 360 &&
           std::isfinite(saturation) && saturation >= 0 && saturation <= 1;
}

// Fixed value (brightness): show hue and saturation, not scene lighting.
inline std::uint32_t rgb(double hueDeg, double saturation) {
    if (!valid(hueDeg, saturation)) return 0x242424;
    auto channel = [=](int k) {
        const double sector = std::fmod(k + hueDeg / 60, 6.);
        return std::uint32_t(std::lround(255 * (1 - saturation * std::max(0., std::min({sector, 4 - sector, 1.})))));
    };
    return (channel(5) << 16) | (channel(3) << 8) | channel(1);
}

struct Point { int x, y; };
inline Point marker(double hueDeg, double saturation) {
    if (!valid(hueDeg, saturation)) return {-1, -1};
    const double theta = hueDeg * pi / 180.;
    const double radius = wheelRadius * saturation;
    return {wheelCenter + int(std::lround(radius * std::sin(theta))),
            wheelCenter - int(std::lround(radius * std::cos(theta)))};
}

inline void paint(Wheel& wheel, std::uint32_t background) {
    for (int y = 0; y < wheelSize; ++y) {
        for (int x = 0; x < wheelSize; ++x) {
            const int dx = x - wheelCenter, dy = y - wheelCenter;
            const int distanceSq = dx * dx + dy * dy;
            auto& pixel = wheel[y * wheelSize + x];
            if (distanceSq > wheelRadius * wheelRadius) { pixel = background; continue; }
            const double angle = std::atan2(double(dx), double(-dy)) * 180. / pi;
            pixel = rgb(angle < 0 ? angle + 360. : angle, std::sqrt(distanceSq) / wheelRadius);
        }
    }
}
} // namespace toggle_view
