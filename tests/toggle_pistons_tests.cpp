#include <cassert>
#include <cstdio>
#include "subsystems/toggle_pistons.hpp"
#include "subsystems/claw.hpp"

namespace robot { bool autonomousEnabled() { return false; } }

using robot::subsystems::TogglePistons;
using robot::subsystems::TogglePistonsConfig;
using robot::subsystems::TogglePosition;

void expect(const TogglePistons& toggles, TogglePosition position, bool value) {
    assert(toggles.position() == position);
    assert(pros::adi::valveWrites.back().port == 'G');
    assert(pros::adi::valveWrites.back().value == value);
}
void checkPolarity(bool upValue) {
    const auto beforeConstruction = pros::adi::valveWrites.size();
    TogglePistons toggles({'G', upValue});
    assert(pros::adi::valveWrites.size() == beforeConstruction + 1); // One solenoid, not two.
    expect(toggles, TogglePosition::Up, upValue); // No constructor DOWN pulse.
    toggles.initialize();
    expect(toggles, TogglePosition::Up, upValue);
    toggles.deploy();
    expect(toggles, TogglePosition::Down, !upValue);
    auto writes = pros::adi::valveWrites.size();
    toggles.initialize(); // Repeated initialization is not a mode-transition reset.
    assert(pros::adi::valveWrites.size() == writes);
    toggles.raise(); // Pre-match explicitly restores UP.
    expect(toggles, TogglePosition::Up, upValue);

    toggles.beginDriverControl(false);
    writes = pros::adi::valveWrites.size();
    toggles.updateDriverInput(true, true);
    assert(pros::adi::valveWrites.size() == writes + 1);
    expect(toggles, TogglePosition::Down, !upValue);
    writes = pros::adi::valveWrites.size();
    for (int i = 0; i < 100; ++i) toggles.updateDriverInput(true, true);
    assert(pros::adi::valveWrites.size() == writes); // Held R2 never repeats.
    toggles.updateDriverInput(true, false);
    toggles.updateDriverInput(true, true);
    expect(toggles, TogglePosition::Up, upValue);
    toggles.updateDriverInput(true, false);
    toggles.updateDriverInput(true, true);
    expect(toggles, TogglePosition::Down, !upValue);

    writes = pros::adi::valveWrites.size();
    toggles.updateDriverInput(false, false);
    toggles.updateDriverInput(false, true);
    toggles.updateDriverInput(true, true); // A disabled press cannot queue a toggle.
    assert(pros::adi::valveWrites.size() == writes);
    expect(toggles, TogglePosition::Down, !upValue);
    toggles.beginDriverControl(true); // Held on re-entry must be released first.
    toggles.updateDriverInput(true, true);
    assert(pros::adi::valveWrites.size() == writes);
    toggles.updateDriverInput(true, false);
    toggles.updateDriverInput(true, true);
    expect(toggles, TogglePosition::Up, upValue);

    toggles.deploy(); // Automatic autonomous entry command, independent of prior state.
    expect(toggles, TogglePosition::Down, !upValue);
    writes = pros::adi::valveWrites.size();
    toggles.beginDriverControl(false);
    toggles.updateDriverInput(true, false);
    assert(pros::adi::valveWrites.size() == writes); // Driver entry retains deployment.
    toggles.toggle();
    expect(toggles, TogglePosition::Up, upValue);
    toggles.updateDriverInput(false, true);
    expect(toggles, TogglePosition::Up, upValue); // Disable also retains UP.

    TogglePistons restarted({'G', upValue});
    restarted.initialize();
    expect(restarted, TogglePosition::Up, upValue);
}
int main() {
    assert(TogglePistonsConfig{}.port == 'G');
    assert(TogglePistonsConfig{}.upValue == true); // Operator-requested inverted polarity.
    assert(TogglePistonsConfig{}.port != robot::subsystems::ClawConfig{}.port);
    checkPolarity(false);
    checkPolarity(true);

    robot::subsystems::Claw claw;
    claw.initialize();
    const auto clawPosition = claw.position();
    TogglePistons toggles;
    toggles.initialize();
    auto before = pros::adi::valveWrites.size();
    toggles.beginDriverControl(false);
    toggles.updateDriverInput(true, true);
    assert(pros::adi::valveWrites.size() == before + 1);
    expect(toggles, TogglePosition::Down, false);
    assert(claw.position() == clawPosition); // G operation never writes H.
    const auto togglePosition = toggles.position();
    claw.toggle();
    claw.serviceOutput(); // The legacy claw publishes intent; its output owner writes H.
    assert(pros::adi::valveWrites.back().port == 'H');
    assert(toggles.position() == togglePosition);
    std::puts("Toggle G: startup, polarity, R2 edges, retention and claw isolation: PASS");
}
