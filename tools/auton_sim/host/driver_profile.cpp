// Build an input-only profile on the host. No device construction or PROS runtime.
// driveCurve.hpp is injected by the host compiler for both translation units.
#include "robot/driver_controls.hpp"
#include "subsystems/cascade_config.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <vector>

namespace {
// Breadth-first enumeration: index 0 is the neutral/disarmed power-on state.
// Compare controller values, never their object representation or padding.
void transitions() {
    std::vector<driver_controls::Controller> states(1);
    std::cout << '[';
    for (std::size_t i = 0; i < states.size(); ++i) {
        if (i) std::cout << ',';
        std::cout << '[';
        for (unsigned mask = 0; mask < 32; ++mask) {
            auto next = states[i];
            const auto action = next.update({.enabled = true,
                .l1 = bool(mask & 1), .l2 = bool(mask & 2), .b = bool(mask & 4),
                .r1 = bool(mask & 8), .r2 = bool(mask & 16)});
            const auto found = std::find(states.begin(), states.end(), next);
            const auto index = found - states.begin();
            if (found == states.end()) states.push_back(next);
            if (mask) std::cout << ',';
            std::cout << '[' << index << ',' << action.raise << ',' << action.lower
                      << ',' << action.home << ',' << action.claw << ']';
        }
        std::cout << ']';
    }
    std::cout << ']';
}

void axis(int driver_controls::Axes::*member) {
    lemlib::ExpoDriveCurve curve(drive_bringup::curveDeadband, drive_bringup::curveMinOutput,
                                drive_bringup::curveGain);
    std::cout << '[';
    for (int raw = -127; raw <= 127; ++raw) {
        if (raw != -127) std::cout << ',';
        const auto axes = driver_controls::drive(raw, raw);
        std::cout << std::lround(curve.curve(axes.*member)); // Chassis::arcade, before mixing
    }
    std::cout << ']';
}
} // namespace

int main() {
    const auto& home = cascade_bringup::switchReturnConfig;
    std::cout << R"({"transitions":)";
    transitions();
    std::cout << R"(,"throttle":)";
    axis(&driver_controls::Axes::throttle);
    std::cout << R"(,"turn":)";
    axis(&driver_controls::Axes::steer);
    std::cout << R"(,"manualMv":)" << cascade_manual::driverVoltageMv
              << R"(,"downMv":)" << home.downMv << R"(,"seatMv":)" << home.seatMv
              << R"(,"seatMs":)" << home.seatMs << R"(,"timeoutMs":)" << home.timeoutMs
              << R"(,"outtakeMs":)" << driver_controls::ClawButtons::outtakeMs
              << R"(,"config":{"wheelDiameterIn":)" << drive_bringup::wheelDiameterIn
              << R"(,"wheelRpm":)" << drive_bringup::wheelRpm
              << R"(,"trackWidthIn":)" << drive_bringup::trackWidthIn
              << R"(,"bottomHeightIn":)" << cascade_bringup::bottomHeightIn << "}}\n";
}
