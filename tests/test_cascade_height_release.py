"""Run the entire production cascade adapter with real estimator/claw logic."""
from pathlib import Path
import re
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class CascadeHeightReleaseTests(unittest.TestCase):
    def test_sampler_and_public_api(self):
        adapter = (ROOT / "src/subsystems/cascade.cpp").read_text()
        # Keep all adapter logic, including its anonymous-namespace sampler.
        # Only hardware includes are replaced by the host declarations below.
        adapter = re.sub(r'^#include "pros/[^\n]+"\n', "", adapter, flags=re.MULTILINE)
        scenarios = (
            "profile", "strict_threshold", "already_below", "at_bottom", "below_bottom",
            "quick_profile", "quick_floor", "final_sample", "validation", "direct_close", "cancel",
            "cancel_restart", "cancel_restart_active", "queued_stop", "timeout", "disconnect", "invalid_read", "discontinuity",
            "disabled", "driver_b", "waits", "stalled_sampler", "legacy_voltage", "legacy_below_floor", "driver_y",
            "driver_y_rotation_fault", "driver_y_motor_fault",
            "driver_color_toggle", "color_classification",
            "replace_pending", "replace_running", "replaced_waiter",
            "ack_then_stop", "ack_then_replace",
        )
        with tempfile.TemporaryDirectory(prefix="8275k-height-release-") as directory:
            directory = Path(directory)
            (directory / "cascade_adapter_under_test.inc").write_text(adapter)
            executable = directory / "cascade-height-release"
            subprocess.run([
                "clang++", "-std=c++20", "-Wall", "-Wextra", "-Werror",
                "-fsanitize=address,undefined", "-g", "-I", str(directory),
                "-I", str(ROOT / "tests/fakes"), "-I", str(ROOT / "include"),
                str(ROOT / "tests/cascade_height_release_tests.cpp"),
                str(ROOT / "src/cascade/estimator.cpp"),
                str(ROOT / "src/subsystems/claw.cpp"),
                "-o", str(executable),
            ], cwd=ROOT, check=True, timeout=150)
            # A fresh process resets every production static, just like booting.
            for scenario in scenarios:
                with self.subTest(scenario=scenario):
                    subprocess.run([str(executable), scenario], check=True, timeout=10)


if __name__ == "__main__":
    unittest.main()

