#pragma once
// Host-only motor spy. Firmware uses include/pros/motors.hpp instead.
#include <cstdint>
#include <vector>

namespace pros {
inline namespace v5 {
enum class MotorGears { red = 0, green = 1, blue = 2, invalid = 3 };
enum class MotorBrake { coast = 0, brake = 1, hold = 2, invalid = 3 };
enum class MotorUnits { degrees = 0, rotations = 1, counts = 2, invalid = 3 };
}
inline constexpr auto E_MOTOR_GEARSET_18 = MotorGears::green;
inline constexpr auto E_MOTOR_BRAKE_COAST = MotorBrake::coast;

namespace motor_test {
struct Construction { std::int8_t port; MotorGears gears; };
struct MotorWrite { std::int8_t port; std::int32_t voltage; bool calledBrake = false; std::int32_t rpm = 0; };
struct BrakeWrite { std::int8_t port; MotorBrake mode; };
inline std::vector<Construction> constructions;
inline std::vector<MotorWrite> commands;
inline std::vector<BrakeWrite> brakeWrites;
inline bool installed = true;
inline std::int32_t currentMa = 0;
inline std::int32_t voltage() { return commands.empty() ? 0 : commands.back().voltage; }
inline std::int32_t velocity() { return commands.empty() ? 0 : commands.back().rpm; }
}

inline namespace v5 {
class Motor {
  public:
    explicit Motor(std::int8_t port, MotorGears gears = MotorGears::invalid,
                   MotorUnits = MotorUnits::invalid) : port_(port) {
        motor_test::constructions.push_back({port, gears});
    }
    std::int32_t move_voltage(std::int32_t voltage) const {
        motor_test::commands.push_back({port_, voltage});
        return 1;
    }
    std::int32_t move_velocity(std::int32_t rpm) const {
        motor_test::commands.push_back({port_, 0, false, rpm});
        return 1;
    }
    std::int32_t brake() const {
        motor_test::commands.push_back({port_, 0, true});
        return 1;
    }
    std::int32_t set_brake_mode(MotorBrake mode) const {
        motor_test::brakeWrites.push_back({port_, mode});
        return 1;
    }
    bool is_installed() const { return motor_test::installed; }
    std::int32_t get_current_draw() const { return motor_test::currentMa; }
  private:
    std::int8_t port_;
};
}
}
