"""Execute the production driver loop and claw adapter against host-only devices."""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class DriverClawTests(unittest.TestCase):
    def test_autonomous_carry_delay_and_cancellation(self):
        source = (ROOT / "src/robot/superstructure.cpp").read_text()
        service = source[source.index("void Superstructure::serviceClaw() {"):
                         source.index("} // namespace robot")]
        fixture = r'''
            #include <cassert>
            #include "robot/intake_lift_delay.hpp"
            #include "subsystems/cascade_config.hpp"
            unsigned now = 0, generation = 1, requests = 0;
            bool capture = false, retained = false, available = true;
            namespace pros { unsigned millis() { return now; } }
            namespace cascade_bringup {
                unsigned captureLiftGeneration() { return generation; }
                bool canMoveToCarryHeightInAutonomous(unsigned token) {
                    return available && token == generation;
                }
                bool moveToCarryHeightInAutonomous(unsigned token) {
                    assert(canMoveToCarryHeightInAutonomous(token));
                    ++requests;
                    return true;
                }
            }
            namespace robot {
                struct Claw {
                    void service() {}
                    bool consumeAutonomousCapture() { bool edge = capture; capture = false; return edge; }
                    bool autonomousCaptureConfirmed() { return retained; }
                };
                class Superstructure { Claw claw_; public: void serviceClaw(); };
                // SERVICE
            }
            int main() {
                static_assert(cascade_bringup::intakeCarryHeightIn == 8);
                robot::Superstructure bot;
                auto tick = [&](unsigned time) { now = time; bot.serviceClaw(); };
                capture = retained = true;
                tick(100); assert(requests == 0 && retained);
                tick(299); assert(requests == 0 && retained);
                tick(300); assert(requests == 1);
                tick(800); assert(requests == 1); // One shot.

                capture = true;
                tick(1000);
                retained = false; // Outtake, disable, or disconnect before time.
                tick(1100);
                retained = true;
                tick(1200); assert(requests == 1);

                capture = true;
                tick(2000);
                ++generation; // A new explicit lift request/stop takes precedence.
                tick(2100);
                tick(2300); assert(requests == 1);

                capture = true;
                available = false; // The toggle or route already owns lift.
                tick(3000);
                available = true;
                tick(3400); assert(requests == 1);

                capture = true;
                tick(0xfffffff0u);
                tick(183); assert(requests == 1);
                tick(184); assert(requests == 2);
            }
        '''.replace("// SERVICE", service)
        with tempfile.TemporaryDirectory(prefix="8275k-auton-carry-") as directory:
            executable = Path(directory) / "auton-carry"
            subprocess.run(["clang++", "-std=c++20", "-Wall", "-Wextra", "-Werror", "-I", str(ROOT / "include"),
                            "-x", "c++", "-", "-o", str(executable)], input=fixture, text=True, check=True, timeout=60)
            subprocess.run([str(executable)], check=True, timeout=10)

    def test_claw_and_y_return_controls_are_independent(self):
        source = (ROOT / "src/main.cpp").read_text()
        start = source.index("void opcontrol() {")
        # opcontrol is the final function; assert this to avoid copying unrelated code.
        driver = source[start:]
        self.assertTrue(driver.rstrip().endswith("}"))
        with tempfile.TemporaryDirectory(prefix="8275k-driver-claw-") as directory:
            directory = Path(directory)
            (directory / "opcontrol_under_test.inc").write_text(driver)
            executable = directory / "driver-claw"
            subprocess.run([
                "clang++", "-std=c++20", "-Wall", "-Wextra", "-Werror",
                "-fsanitize=address,undefined", "-g", "-I", str(directory),
                "-I", str(ROOT / "tests/fakes"), "-I", str(ROOT / "include"),
                str(ROOT / "tests/driver_claw_tests.cpp"),
                str(ROOT / "src/subsystems/claw.cpp"),
                str(ROOT / "src/subsystems/ratchet_claw.cpp"),
                str(ROOT / "src/subsystems/toggle_pistons.cpp"),
                "-o", str(executable),
            ], cwd=ROOT, check=True, timeout=60)
            subprocess.run([str(executable)], check=True, timeout=10)


if __name__ == "__main__":
    unittest.main()
