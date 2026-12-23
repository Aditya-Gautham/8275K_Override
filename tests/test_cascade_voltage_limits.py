"""Exercise actual request-publication code with fake clock/competition state."""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class CascadeVoltageLimitsTests(unittest.TestCase):
    def test_real_request_functions(self):
        adapter = (ROOT / "src/subsystems/cascade.cpp").read_text()
        gate = adapter[adapter.index("bool Cascade::heightEnabled("):
                       adapter.index("cascade_home::State Cascade::breakawayHeightState()")]
        publish = adapter[adapter.index("bool Cascade::startHeightRequest("):
                          adapter.index("bool Cascade::runBreakawayTest()")]
        calls = adapter[adapter.index("bool Cascade::moveToHeight("):
                        adapter.index("bool Cascade::heightMotionHealthy()")]
        request = (gate + publish + calls).replace("Cascade::", "").replace("robot::autonomousEnabled()", "autonomousEnabled()")
        harness = (ROOT / "tests/cascade_voltage_request_tests.cpp").read_text()
        source = harness.replace("// ACTUAL_REQUEST_IMPLEMENTATION", request)
        with tempfile.TemporaryDirectory(prefix="8275k-voltage-test-") as directory:
            executable = Path(directory) / "voltage-test"
            subprocess.run(["clang++", "-std=c++20", "-Wall", "-Wextra", "-Werror",
                            "-I", str(ROOT / "include"), "-x", "c++", "-", "-o", str(executable)],
                           cwd=ROOT, input=source, text=True, check=True)
            subprocess.run([str(executable)], check=True)

    def test_sampler_owned_limits(self):
        adapter = (ROOT / "src/subsystems/cascade.cpp").read_text()
        sample = adapter[adapter.index("void Cascade::sample()"):adapter.index("void Cascade::sampleTask()")]
        self.assertIn("config.minVoltageMv = requestedMinVoltageMv.load()", sample)
        self.assertIn("config.maxVoltageMv = requestedMaxVoltageMv.load()", sample)
        publish = adapter[adapter.index("bool Cascade::startHeightRequest("):adapter.index("bool Cascade::runBreakawayTest()")]
        for field in ("requestedMinVoltageMv.store", "requestedMaxVoltageMv.store"):
            self.assertLess(publish.index(field), publish.index("heightPending.store(true)"))
        health = adapter[adapter.index("bool Cascade::heightMotionHealthy()"):adapter.index("bool Cascade::waitForHeight()")]
        self.assertNotIn("heightStartRejected", health) # Rejected attempts cannot poison an accepted request.
        self.assertIn("cascade_home::SwitchReturnController returnHome{cascade_config::switchReturnConfig}",
                      (ROOT / "include/subsystems/cascade.hpp").read_text())

    def test_replaced_waiter_cannot_cancel_new_request(self):
        adapter = (ROOT / "src/subsystems/cascade.cpp").read_text()
        actual = adapter[adapter.index("bool Cascade::heightMotionHealthy()"):adapter.index("void Cascade::stop()")]
        source = r'''
        #include <atomic>
        #include <cassert>
        #include <functional>
        #include "subsystems/cascade_config.hpp"
        namespace pros {
            std::function<void()> duringDelay;
            uint32_t millis() { return 100; }
            void delay(unsigned ms) { assert(ms == 10); duringDelay(); }
        }
        namespace fixture {
            using namespace robot::subsystems::cascade_config;
            bool enabled = true;
            bool autonomousEnabled() { return enabled; }
            std::atomic<unsigned> heightEpoch{1}, requestedHeightEpoch{1};
            std::atomic<bool> heightPending{false}, heightFeedbackHealthy{true};
            std::atomic<uint32_t> heightFeedbackAt{100}, requestedStarted{100}, requestedTimeout{1000};
            std::atomic<cascade_home::Phase> heightPhase{cascade_home::Phase::Running};
            // ACTUAL_WAITER
        }
        int main() {
            using namespace fixture;
            // Replacement while the old caller waits: leave the new job intact.
            pros::duringDelay = [] { ++heightEpoch; requestedHeightEpoch = heightEpoch.load(); heightPending = true; };
            assert(!waitForHeight());
            assert(heightEpoch == 2 && requestedHeightEpoch == 2 && heightPending);
            assert(heightPhase == cascade_home::Phase::Running);
            // The new job can complete normally, with no extra cancellation.
            pros::duringDelay = [] { heightPending = false; heightPhase = cascade_home::Phase::Completed; };
            assert(waitForHeight());
            assert(heightEpoch == 2);
            // Existing fault, timeout and disable behavior still invalidates its own job.
            for (auto phase : {cascade_home::Phase::SensorFault, cascade_home::Phase::TimedOut}) {
                requestedHeightEpoch = heightEpoch.load();
                heightPhase = phase;
                assert(!waitForHeight());
                assert(heightEpoch == requestedHeightEpoch + 1);
            }
            requestedHeightEpoch = heightEpoch.load();
            heightPhase = cascade_home::Phase::Running;
            pros::duringDelay = [] { enabled = false; };
            assert(!waitForHeight());
            assert(heightEpoch == requestedHeightEpoch + 1);
        }
        '''.replace("// ACTUAL_WAITER", actual.replace("Cascade::", "").replace("robot::autonomousEnabled()", "autonomousEnabled()").replace("heightMotionHealthy() const", "heightMotionHealthy()"))
        with tempfile.TemporaryDirectory(prefix="8275k-lift-wait-test-") as directory:
            executable = Path(directory) / "wait-test"
            subprocess.run(["clang++", "-std=c++20", "-Wall", "-Wextra", "-Werror",
                            "-I", str(ROOT / "include"), "-x", "c++", "-", "-o", str(executable)],
                           cwd=ROOT, input=source, text=True, check=True)
            subprocess.run([str(executable)], check=True)


if __name__ == "__main__":
    unittest.main()
