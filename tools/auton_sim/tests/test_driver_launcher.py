"""Driver and Auton launch checks with no browser, server, or hardware access."""
from importlib.util import module_from_spec, spec_from_file_location
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools"))
spec = spec_from_file_location("driver_sim", ROOT / "tools/driver_sim.py")
launcher = module_from_spec(spec)
spec.loader.exec_module(launcher)
STATUS = dict(service="8275k-driver-v1", connected=False, message="Keyboard available",
              backendRevision=launcher.backend_revision(), sourceName=launcher.DEFAULT_SOURCE)
URL = "http://127.0.0.1:8767/#driver"


class DriverLauncherTest(unittest.TestCase):
    def test_stale_or_different_source_server_is_not_reused(self):
        old = {**STATUS, "backendRevision": "old"}
        other = {**STATUS, "sourceName": "/some-other/autons.cpp"}
        with patch.object(launcher, "probe", side_effect=[old, other, STATUS]) as probe:
            self.assertEqual(launcher.select_backend(8767, STATUS["backendRevision"]), (8769, STATUS))
        self.assertEqual([call.args[0] for call in probe.call_args_list], [8767, 8768, 8769])

    def test_older_server_without_version_uses_free_port(self):
        old = dict(service="8275k-driver-v1", connected=False, message="Keyboard available")
        with patch.object(launcher, "probe", side_effect=[old, None]):
            self.assertEqual(launcher.select_backend(8767, STATUS["backendRevision"]), (8768, None))

    def test_command_palette_task(self):
        for folder in [ROOT, ROOT.parent]:
            if folder != ROOT and not (folder / "8275K-Skills.code-workspace").exists():
                continue  # Standalone checkout, outside the parent workspace.
            tasks = json.loads((folder / ".vscode/tasks.json").read_text())["tasks"]
            expand = lambda value: Path(value.replace("${workspaceFolder}", str(folder))).resolve()
            for mode, flags in [("Auton", ["--auton"]), ("Driver", [])]:
                matching = [t for t in tasks if t["label"] == f"8275K: {mode} Simulator"]
                self.assertEqual(len(matching), 1)
                task = matching[0]
                self.assertEqual(task["command"], "python3")
                self.assertEqual(task["args"][0], "-u")
                self.assertEqual(expand(task["args"][1]), launcher.SERVER.with_name("driver_sim.py"))
                self.assertEqual(task["args"][2:], flags)
                self.assertEqual(expand(task["options"]["cwd"]), ROOT)

    @patch.object(launcher.sys, "platform", "darwin")
    @patch.dict(launcher.os.environ, {"PATH": "/usr/bin:/bin"}, clear=True)
    @patch.object(launcher.shutil, "which", side_effect=[None, "/opt/homebrew/bin/node"])
    def test_homebrew_fallback_affects_only_the_server(self, which):
        self.assertEqual(launcher.server_env()["PATH"], "/usr/bin:/bin:/opt/homebrew/bin")
        self.assertEqual(launcher.os.environ["PATH"], "/usr/bin:/bin")
        which.assert_called_with("node", path="/opt/homebrew/bin:/usr/local/bin")

    @patch.object(launcher.sys, "platform", "darwin")
    @patch.object(launcher.shutil, "which", return_value="/existing/node")
    def test_existing_node_is_preferred(self, which):
        self.assertEqual(launcher.server_env().get("PATH"), launcher.os.environ.get("PATH"))
        which.assert_called_once_with("node")

    @patch.object(launcher, "probe", return_value=STATUS)
    @patch.object(launcher.subprocess, "Popen")
    @patch.object(launcher, "open_driver")
    def test_auton_reuses_driver_server_without_a_controller(self, browser, spawn, probe):
        self.assertEqual(launcher.launch(8767, True, auton=True), 0)
        probe.assert_called_once_with(8767)
        browser.assert_called_once_with("http://127.0.0.1:8767/")
        spawn.assert_not_called()

    @patch.object(launcher.time, "sleep")
    @patch.object(launcher, "probe", side_effect=[None, STATUS])
    @patch.object(launcher, "server_env", return_value={"PATH": "/example/bin"})
    @patch.object(launcher.subprocess, "Popen")
    @patch.object(launcher, "open_driver")
    def test_auton_starts_the_shared_backend_and_opens_the_field(self, browser, spawn, env, probe, sleep):
        child = spawn.return_value
        child.poll.side_effect = [None, 0]
        child.wait.return_value = 0
        self.assertEqual(launcher.launch(8860, True, auton=True), 0)
        self.assertEqual(spawn.call_args.args[0][2:],
                         [str(launcher.SERVER), "--picker", "--no-browser", "--port", "8860"])
        self.assertEqual(spawn.call_args.kwargs["env"], env.return_value)
        browser.assert_called_once_with("http://127.0.0.1:8860/")

    @patch.object(launcher, "HTTPConnection")
    @patch.object(launcher.subprocess, "Popen")
    @patch.object(launcher, "open_driver")
    def test_no_controller_still_reopens_existing_simulator(self, browser, spawn, connection):
        response = connection.return_value.getresponse.return_value
        response.status = 200
        response.read.return_value = json.dumps(STATUS).encode()
        self.assertEqual(launcher.launch(8767, True), 0)
        connection.return_value.request.assert_called_once_with("GET", "/api/driver/status")
        browser.assert_called_once_with(URL)
        spawn.assert_not_called()

    @patch.object(launcher, "HTTPConnection")
    @patch.object(launcher.subprocess, "Popen")
    @patch.object(launcher, "open_driver")
    def test_busy_port_does_not_launch_or_follow_redirects(self, browser, spawn, connection):
        response = connection.return_value.getresponse.return_value
        for code, payload in [(302, b""), (200, b"not json"), (200, b'{"service":"another-app"}')]:
            response.status, response.read.return_value = code, payload
            with self.assertRaisesRegex(RuntimeError, "Port 8767"):
                launcher.launch(8767, True)
        browser.assert_not_called()
        spawn.assert_not_called()

    @patch.object(launcher.time, "sleep")
    @patch.object(launcher, "probe", side_effect=[None, None, STATUS])
    @patch.object(launcher.subprocess, "Popen")
    @patch.object(launcher, "open_driver")
    def test_new_server_opens_only_when_ready(self, browser, spawn, probe, sleep):
        child = spawn.return_value
        child.poll.side_effect = [None, None, 0]
        child.wait.return_value = 0
        self.assertEqual(launcher.launch(8767, True), 0)
        self.assertEqual(spawn.call_args.args[0][2:],
                         [str(launcher.SERVER), "--driver", "--no-browser", "--port", "8767"])
        self.assertEqual(probe.call_count, 3)
        browser.assert_called_once_with(URL)
        child.terminate.assert_not_called()

    @patch.object(launcher.time, "sleep")
    @patch.object(launcher, "probe", side_effect=[None, STATUS])
    @patch.object(launcher.subprocess, "Popen")
    @patch.object(launcher, "open_driver", side_effect=KeyboardInterrupt)
    def test_stop_terminates_only_child(self, browser, spawn, probe, sleep):
        spawn.return_value.poll.return_value = None
        with self.assertRaises(KeyboardInterrupt):
            launcher.launch(8767, True)
        spawn.return_value.terminate.assert_called_once()


if __name__ == "__main__":
    unittest.main()
