#pragma once
// Host-only fake. Firmware builds use the real PROS header in include/pros/.
#include <cstdint>
#include <vector>

namespace pros::adi {
struct ValveWrite { std::uint8_t port; bool value; };
inline std::vector<ValveWrite> valveWrites;
class DigitalOut {
  public:
    explicit DigitalOut(std::uint8_t port, bool initial = false) : port_(port) {
        set_value(initial);
    }
    std::int32_t set_value(bool value) {
        valveWrites.push_back({port_, value});
        return 1;
    }
  private:
    std::uint8_t port_;
};
} // namespace pros::adi
