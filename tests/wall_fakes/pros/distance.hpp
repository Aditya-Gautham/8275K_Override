#pragma once
#include <algorithm>
#include <cstdint>
#include <vector>
namespace pros {
class Distance {
public:
    std::vector<std::int32_t> readings{0};
    std::int32_t confidence=63;
    unsigned reads=0;
    std::int32_t get_distance() {
        const auto index=std::min<std::size_t>(reads++,readings.size()-1);
        return readings[index];
    }
    std::int32_t get_confidence() { return confidence; }
};
}
