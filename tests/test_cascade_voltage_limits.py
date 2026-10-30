"""Exercise actual request-publication code with fake clock/competition state."""
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class CascadeVoltageLimitsTests(unittest.TestCase):
    def test_real_request_functions(self):
        adapter = (ROOT / "src/subsystems/cascade.cpp").read_text()
        request = adapter[adapter.index("namespace {\nbool startHeightRequest("):
                          adapter.index("bool heightMotionHealthy()")]
        blocking = adapter[adapter.index("bool moveToHeight("):adapter.index("void stop()")]
        harness = (ROOT / "tests/cascade_voltage_request_tests.cpp").read_text()
        source = harness.replace("// ACTUAL_REQUEST_IMPLEMENTATION", request).replace(
            "// ACTUAL_BLOCKING_IMPLEMENTATION", blocking)
        with tempfile.TemporaryDirectory(prefix="8275k-voltage-test-") as directory:
            executable = Path(directory) / "voltage-test"
            subprocess.run(["clang++", "-std=c++20", "-Wall", "-Wextra", "-Werror",
                            "-I", str(ROOT / "include"), "-x", "c++", "-", "-o", str(executable)],
                           cwd=ROOT, input=source, text=True, check=True)
            subprocess.run([str(executable)], check=True)

    def test_sampler_owned_limits(self):
        adapter = (ROOT / "src/subsystems/cascade.cpp").read_text()
        sample = adapter[adapter.index("void sample()"):adapter.index("void sampleTask()")]
        self.assertIn("config.minVoltageMv = requestedMinVoltageMv.load()", sample)
        self.assertIn("config.maxVoltageMv = requestedMaxVoltageMv.load()", sample)
        publish = adapter[adapter.index("bool startHeightRequest("):adapter.index("} // namespace", adapter.index("bool startHeightRequest("))]
        for field in ("requestedMinVoltageMv.store", "requestedMaxVoltageMv.store"):
            self.assertLess(publish.index(field), publish.index("heightPending.store(true)"))
        health = adapter[adapter.index("bool heightMotionHealthy()"):adapter.index("bool waitForHeight()")]
        self.assertNotIn("heightStartRejected", health) # Rejected attempts cannot poison an accepted request.
        self.assertIn("cascade_home::PidController returnHome(returnHomeConfig)", adapter)


if __name__ == "__main__":
    unittest.main()
