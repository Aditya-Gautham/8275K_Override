"""Execute the production driver loop and claw adapter against host-only devices."""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class DriverClawTests(unittest.TestCase):
    def test_four_pin_opens_driver_skills_and_hands_back_controls(self):
        source = (ROOT / "src/main.cpp").read_text()
        mode = source[source.index("enum class LocalAuton"):source.index("pros::Distance* robot::distanceSensor")]
        callbacks = source[source.index("void autonomous() {"):]
        with tempfile.TemporaryDirectory(prefix="8275k-driver-skills-") as directory:
            directory = Path(directory)
            (directory / "driver_skills_mode_under_test.inc").write_text(mode)
            (directory / "driver_skills_callbacks_under_test.inc").write_text(callbacks)
            executable = directory / "driver-skills"
            subprocess.run(["clang++", "-std=c++20", "-Wall", "-Wextra", "-Werror",
                            "-I", str(directory), "-I", str(ROOT / "include"),
                            str(ROOT / "tests/driver_skills_tests.cpp"), "-o", str(executable)],
                           cwd=ROOT, check=True, timeout=30)
            for scenario in ("field", "match", "cancel", "disable", "practice"):
                with self.subTest(scenario=scenario):
                    subprocess.run([str(executable), scenario], check=True, timeout=5)

    def test_bottom_contact_and_autonomous_lift_assist(self):
        source = (ROOT / "src/robot/superstructure.cpp").read_text()
        service = source[source.index("void Superstructure::serviceClaw() {"):
                         source.index("} // namespace robot")]
        fixture = r'''
            #include <cassert>
            #include <optional>
            #include "robot/intake_lift_delay.hpp"
            #include "subsystems/cascade_config.hpp"
            bool homeContact = false;
            bool liftAvailable = true;
            unsigned now = 0, trip = 0, generation = 1, liftRequests = 0, matchloadRequests = 0;
            namespace pros { unsigned millis() { return now; } }
            struct Cascade {
                bool consumeDriverHomeContact() { bool edge = homeContact; homeContact = false; return edge; }
                std::optional<uint32_t> consumeClawRelease() { return std::nullopt; }
                unsigned captureLiftGeneration() { return generation; }
                bool canMoveToCarryHeightInAutonomous(unsigned token) { return liftAvailable && token == generation; }
                bool moveToCarryHeightInAutonomous(unsigned token) {
                    assert(canMoveToCarryHeightInAutonomous(token));
                    ++liftRequests;
                    return true;
                }
            };
            namespace robot {
                struct Claw {
                    void service(bool home) { if (home) ++matchloadRequests; }
                    unsigned closeTripToken() const { return trip; }
                    bool openIfCurrent(uint32_t) { assert(false && "no release requested in this fixture"); return false; }
                };
                class Superstructure {
                    Claw claw_;
                    Cascade cascade_;
                    IntakeLiftDelay autonCarry_{subsystems::cascade_config::intakeCarryDelayMs};
                  public:
                    void serviceClaw();
                };
                // SERVICE
            }
            int main() {
                robot::Superstructure bot;
                bot.serviceClaw(); assert(matchloadRequests == 0);
                homeContact = true;
                bot.serviceClaw(); assert(matchloadRequests == 1);
                bot.serviceClaw(); assert(matchloadRequests == 1);
                auto tick = [&](unsigned time) { now = time; bot.serviceClaw(); };
                trip = 1;
                tick(100);
                tick(299); assert(liftRequests == 0);
                tick(300); assert(liftRequests == 1);
                tick(700); assert(liftRequests == 1);
                trip = 2;
                tick(1000);
                trip = 0;
                tick(1200); assert(liftRequests == 1); // Close ended before lift request.
                trip = 3;
                tick(1300);
                ++generation;
                tick(1500); assert(liftRequests == 1); // Replaced by an explicit lift request.
                trip = 4;
                liftAvailable = false;
                tick(1800);
                liftAvailable = true;
                tick(2100); assert(liftRequests == 1); // Never defer a skipped trip.
                trip = 5;
                tick(0xfffffff0u);
                tick(183); assert(liftRequests == 1);
                tick(184); assert(liftRequests == 2);
            }
        '''.replace("// SERVICE", service)
        with tempfile.TemporaryDirectory(prefix="8275k-bottom-contact-") as directory:
            executable = Path(directory) / "bottom-contact"
            subprocess.run(["clang++", "-std=c++20", "-Wall", "-Wextra", "-Werror", "-I", str(ROOT / "include"),
                            "-x", "c++", "-", "-o", str(executable)], input=fixture, text=True, check=True, timeout=60)
            subprocess.run([str(executable)], check=True, timeout=10)

    def test_driver_pid_and_b_return(self):
        source = (ROOT / "src/main.cpp").read_text()
        start = source.index("void opcontrol() {")
        # opcontrol is the final function; assert this to avoid copying unrelated code.
        driver = source[start:]
        self.assertTrue(driver.rstrip().endswith("}"))
        with tempfile.TemporaryDirectory(prefix="8275k-driver-claw-") as directory:
            directory = Path(directory)
            (directory / "opcontrol_under_test.inc").write_text(driver)
            superstructure = (ROOT / "src/robot/superstructure.cpp").read_text()
            (directory / "superstructure_driver_under_test.inc").write_text(superstructure[
                superstructure.index("void Superstructure::beginDriverControl("):
                superstructure.index("void Superstructure::serviceClaw(")
            ])
            executable = directory / "driver-claw"
            subprocess.run([
                "clang++", "-std=c++20", "-Wall", "-Wextra", "-Werror",
                "-fsanitize=address,undefined", "-g", "-I", str(directory),
                "-I", str(ROOT / "tests/fakes"), "-I", str(ROOT / "include"),
                str(ROOT / "tests/driver_claw_tests.cpp"),
                str(ROOT / "src/subsystems/claw.cpp"),
                "-o", str(executable),
            ], cwd=ROOT, check=True, timeout=60)
            subprocess.run([str(executable)], check=True, timeout=10)


if __name__ == "__main__":
    unittest.main()
