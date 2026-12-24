"""Run the production cascade and active-toggle adapters with fake hardware."""
from pathlib import Path
import re
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class CascadeHeightReleaseTests(unittest.TestCase):
    def test_sampler_and_public_api(self):
        adapter = (ROOT / "src/subsystems/cascade.cpp").read_text()
        # Keep all adapter logic, including its private sampler.
        # Only hardware includes are replaced by the host declarations below.
        adapter = re.sub(r'^#include "pros/[^\n]+"\n', "", adapter, flags=re.MULTILINE)
        scenarios = (
            "pid_raise", "raise_options", "reject_lower_target",
            "auton_bottom_release", "auton_bottom_seated", "auton_bottom_wait", "auton_bottom_timeout",
            "auton_bottom_reduced_voltage", "auton_bottom_six_volts",
            "auton_bottom_switch_fault", "auton_bottom_motor_fault", "auton_bottom_disable",
            "auton_bottom_replacement", "auton_bottom_reject_driver", "driver_b_home", "driver_intake_lift",
            "scoring_release_once", "scoring_release_at_bottom", "scoring_release_driver",
            "scoring_release_timeout", "scoring_release_sensor_fault", "scoring_release_replacement",
            "scoring_release_cancel", "scoring_release_disable",
            "scoring_release_expired", "scoring_release_seated",
            "auton_intake_lift",
            "driver_b_home_rotation_fault", "driver_b_home_motor_fault", "driver_motor_group", "driver_bottom_manual",
            "driver_switch_already_down", "driver_switch_no_contact", "driver_switch_timeout",
            "driver_switch_read_error", "driver_switch_early_contact",
            "driver_seat_manual", "driver_seat_timeout", "driver_seat_disabled", "driver_seat_read_error",
            "driver_color_toggle", "color_classification",
            "auton_toggle_red", "auton_toggle_blue", "auton_toggle_already_matched",
            "auton_toggle_timeout", "auton_toggle_disconnect", "auton_toggle_bad_feedback",
            "auton_toggle_motor_fault", "auton_toggle_disabled", "auton_toggle_cancel",
            "auton_toggle_invalid", "auton_toggle_lift_busy", "auton_toggle_lift_takeover",
            "auton_toggle_stalled",
        )
        with tempfile.TemporaryDirectory(prefix="8275k-height-release-") as directory:
            directory = Path(directory)
            (directory / "cascade_adapter_under_test.inc").write_text(adapter)
            # Compile the real toggle implementation against the same fake
            # PROS classes supplied by the C++ harness.
            (directory / "active_toggle_under_test.inc").write_text(
                (ROOT / "src/subsystems/active_toggle.cpp").read_text())
            (directory / "subsystems").mkdir()
            for name in ("active_toggle.hpp", "cascade.hpp"):
                header = (ROOT / "include/subsystems" / name).read_text()
                (directory / "subsystems" / name).write_text(
                    re.sub(r'^#include "pros/[^\n]+"\n', "", header, flags=re.MULTILINE))
            executable = directory / "cascade-height-release"
            subprocess.run([
                "clang++", "-std=c++20", "-Wall", "-Wextra", "-Werror",
                "-fsanitize=address,undefined", "-g", "-I", str(directory),
                "-I", str(ROOT / "tests/fakes"), "-I", str(ROOT / "include"),
                str(ROOT / "tests/cascade_height_release_tests.cpp"),
                str(ROOT / "src/cascade/estimator.cpp"),
                "-o", str(executable),
            ], cwd=ROOT, check=True, timeout=150)
            # A fresh process resets every production static, just like booting.
            for scenario in scenarios:
                with self.subTest(scenario=scenario):
                    subprocess.run([str(executable), scenario], check=True, timeout=10)


if __name__ == "__main__":
    unittest.main()
