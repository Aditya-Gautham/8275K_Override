#pragma once
#include <cstdint>

namespace pros {
namespace rotation_test {
inline std::int8_t port = 0;
inline bool installed = true;
inline std::int32_t angle = 0;
}

class Rotation {
  public:
    explicit Rotation(std::int8_t port) { rotation_test::port = port; }
    bool is_installed() const { return rotation_test::installed; }
    std::int32_t get_angle() const { return rotation_test::angle; }
};
}
