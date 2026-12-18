"""Scope launcher checks; no USB port, browser, or robot process is opened."""
import io
import csv
import json
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import cascade_scope as scope


class ScopeTests(unittest.TestCase):
    def test_default_is_passive_record_not_simulation(self):
        self.assertEqual(scope.argument_parser().parse_args([]).mode, "record")
        self.assertEqual(scope.argument_parser().parse_args([]).port, 0)
        self.assertEqual(scope.argument_parser().parse_args(["--port", "63605"]).port, 63605)

    def test_modes_only_run_existing_local_tools(self):
        root, command = scope.launch_plan("record", "/tmp/cascade scope test")
        self.assertEqual(root, Path("/tmp/cascade scope test").resolve())
        self.assertIn("collect_cascade_test.py", command[2])
        self.assertIn("--no-browser", command)
        self.assertIsNone(scope.launch_plan("replay")[1])
        self.assertNotIn("pros", command)

    def test_status_waiting_complete_incomplete_and_outside_path(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            self.assertIsNone(scope.status(root, "record")["report_url"])
            report = root / "run 1/report.html"
            report.parent.mkdir(); report.write_text("report")
            (root / "latest.json").write_text(json.dumps(dict(report=str(report))))
            info = report.parent / "run.json"
            info.write_text(json.dumps(dict(status="INCOMPLETE", captured_samples=2, expected_samples=3)))
            self.assertIsNotNone(scope.status(root, "record")["report_url"])
            self.assertTrue(scope.status(root, "record")["live"])
            (root / "status.json").write_text(json.dumps(dict(message="PAUSED: USB released")))
            self.assertIn("PAUSED: USB released", scope.status(root, "record")["message"])
            self.assertFalse(scope.status(root, "replay")["live"])
            info.write_text(json.dumps(dict(status="COMPLETE", captured_samples=3, expected_samples=3)))
            value = scope.status(root, "record")
            self.assertEqual(value["capture_status"], "COMPLETE")
            self.assertEqual(value["report_url"], "/files/run%201/report.html")
            info.write_text(json.dumps(dict(status="INCOMPLETE", run=7,
                latest_sample=dict(time_ms=12500, t_ms=2500, raw_deg=-543.2,
                relative_deg=543.2, height_in=15.5, rotation_valid=True, reference_valid=True))))
            value = scope.status(root, "record")
            self.assertEqual(value["latest_sample"]["time_ms"], 12500)
            self.assertEqual(value["latest_sample"]["raw_deg"], -543.2)
            self.assertEqual(value["selected_chunk"], 7)
            self.assertFalse(value["calibration_valid"])
            self.assertNotIn("Latest sample", value["message"])
            (root / "latest.json").write_text(json.dumps(dict(report="/tmp/report.html")))
            self.assertIsNone(scope.status(root, "record")["report_url"])
            child = mock.Mock(); child.poll.return_value = 2
            stopped = scope.status(root, "record", child)
            self.assertIn("exit 2", stopped["message"])
            self.assertEqual(stopped["transport"]["state"], "stopped")

    def test_routes_are_read_only_and_confined(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "report.html").write_text("report")
            (root / "outside.json").symlink_to("/etc/passwd")
            handler = scope.handler_for(root, "replay")
            self.assertFalse(hasattr(handler, "do_POST"))
            def request(path):
                instance = object.__new__(handler)
                instance.path = path; instance.wfile = io.BytesIO()
                instance.send_response = mock.Mock(); instance.send_header = mock.Mock()
                instance.end_headers = mock.Mock(); instance.send_error = mock.Mock()
                instance.do_GET()
                return instance
            self.assertIn(b"Cascade Scope", request("/").wfile.getvalue())
            self.assertIn(b"report_url", request("/status").wfile.getvalue())
            self.assertEqual(json.loads(request("/plot-data").wfile.getvalue()), {"rows": [], "total": 0})
            self.assertEqual(request("/files/report.html").wfile.getvalue(), b"report")
            for path in ("/files/../../etc/passwd", "/files/%2fetc/passwd", "/files/outside.json", "/files/", "/unknown"):
                request(path).send_error.assert_called_once_with(404)

    def test_program_session_and_section_selection(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            sessions = []
            for number, session_id in enumerate(("boot-old", "boot-new"), 1):
                chunks = []
                for run in (1, 2):
                    folder = root / f"{session_id}--run-{run:06d}"
                    folder.mkdir()
                    (folder / "report.html").write_text(session_id)
                    (folder / "run.json").write_text(json.dumps(dict(
                        session=session_id, run=run, status="COMPLETE")))
                    chunks.append(dict(run=run, status="COMPLETE", report=str(folder / "report.html")))
                sessions.append(dict(id=session_id, number=number, chunks=chunks))
            (root / "sessions.json").write_text(json.dumps(dict(latest_session="boot-new", sessions=sessions)))
            value = scope.status(root, "record")
            self.assertEqual(value["selected_session"], "boot-new")
            self.assertEqual(value["selected_chunk"], 2)
            self.assertIn("boot-new--run-000002", value["report_url"])
            old = scope.status(root, "record", selected_session="boot-old", selected_chunk="1")
            self.assertIn("boot-old--run-000001", old["report_url"])
            self.assertEqual(old["latest_session"], "boot-new")
            self.assertEqual(old["selected_chunk"], 1)
            self.assertEqual(old["sessions"][0]["number"], 1)
            # Never silently show a different session for a bad selection.
            for selection in (dict(selected_session="missing"),
                              dict(selected_session="boot-old", selected_chunk="99")):
                self.assertIsNone(scope.status(root, "record", **selection)["report_url"])
            handler = scope.handler_for(root, "record")
            instance = object.__new__(handler)
            instance.path = "/status?session=boot-old&chunk=1"
            instance.wfile = io.BytesIO()
            instance.send_response = mock.Mock(); instance.send_header = mock.Mock()
            instance.end_headers = mock.Mock(); instance.send_error = mock.Mock()
            instance.do_GET()
            self.assertEqual(json.loads(instance.wfile.getvalue())["selected_session"], "boot-old")

    def test_chrome_specific_and_failure_fallback(self):
        with mock.patch.object(scope.sys, "platform", "darwin"), mock.patch.object(scope.subprocess, "run") as run:
            self.assertTrue(scope.open_chrome("http://127.0.0.1:1234/"))
            self.assertEqual(run.call_args.args[0], ["open", "-a", "Google Chrome", "http://127.0.0.1:1234/"])
            run.side_effect = FileNotFoundError()
            self.assertFalse(scope.open_chrome("http://127.0.0.1:1234/"))

    def test_cleanup_only_own_child_and_graceful_interrupt(self):
        child = mock.Mock(pid=123); child.poll.return_value = None
        with mock.patch.object(scope.os, "name", "posix"), mock.patch.object(scope.os, "killpg") as kill:
            scope.stop_child(child)
            kill.assert_called_once_with(123, signal.SIGINT)
            child.wait.assert_called_once_with(timeout=3)
            kill.reset_mock(); child.wait.side_effect = [subprocess.TimeoutExpired("test",3),None]
            scope.stop_child(child)
            self.assertEqual(kill.call_args_list, [mock.call(123,signal.SIGINT),mock.call(123,signal.SIGTERM)])
            child.poll.return_value = 0; kill.reset_mock()
            scope.stop_child(child); kill.assert_not_called()

    def test_live_view_is_compact_and_can_pause_without_stopping_recorder(self):
        for label in ("Live", "Recorded runs", "Run library", "Pause view", "Resume view",
                      "More data", "Recorder details", "No new samples", "USB reconnecting",
                      "Old calibration", "Data gaps", "Samples CSV", "Motors CSV", "Raw records",
                      "Video / ruler alignment", "last_new_sample_unix_s", "/plot-data?"):
            self.assertIn(label, scope.PAGE)
        for pattern in ("<iframe", "window.alert", "CAPTURE ERROR", 'method:"POST"'):
            self.assertNotIn(pattern, scope.PAGE)
        self.assertIn("if(paused&&view==='live')return;", scope.PAGE)

    def test_status_preserves_transport_freshness_and_counts(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "report.html").write_text("report")
            (root / "latest.json").write_text(json.dumps({"report": str(root / "report.html")}))
            (root / "run.json").write_text(json.dumps(dict(captured_samples=32,
                status="INCOMPLETE", missing_ids=[4, 8])))
            (root / "status.json").write_text(json.dumps(dict(message="Connected",
                state="connected", last_new_sample_unix_s=123.25,
                health="error", recent_error="checksum mismatch", invalid_frames=2)))
            value = scope.status(root, "record")
            self.assertEqual(value["transport"]["last_new_sample_unix_s"], 123.25)
            self.assertEqual(value["captured_samples"], 32)
            self.assertEqual(value["missing_records"], 2)
            self.assertTrue(value["data_gaps"])
            self.assertEqual(value["transport"]["health"], "error")
            self.assertEqual(value["transport"]["recent_error"], "checksum mismatch")

    def make_plot_source(self, root, rows):
        (root / "report.html").write_text("report")
        (root / "latest.json").write_text(json.dumps({"report": str(root / "report.html")}))
        (root / "run.json").write_text("{}")
        with (root / "samples.csv").open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)

    def test_plot_values_validity_time_and_voltage(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            rows = [dict(record_id=34, time_ms=1000, t_ms=0, raw_deg=362.1, relative_deg=12.1,
                height_in=8, shaft_velocity_dps=42, command_mv=-12000, rotation_valid=True,
                reference_valid=True, gap_before=True),
                dict(record_id=35, time_ms=1020, t_ms=20, raw_deg=363, relative_deg=13,
                height_in="nan", shaft_velocity_dps=43, command_mv="", rotation_valid=False,
                reference_valid=True, gap_before=False)]
            self.make_plot_source(root, rows)
            (root / "motors.csv").write_text("record_id,motor_index,mv,connected\n34,1,8000,True\n34,2,-7500,True\n34,3,2000,False\n35,1,0,True\n")
            result = scope.plot_data(root, "replay")
            self.assertEqual(result["total"], 2)
            self.assertEqual(result["rows"][0]["t_ms"], 1000)
            self.assertEqual(result["rows"][0]["raw_deg"], 362.1)
            self.assertEqual(result["rows"][0]["command_v"], -12)
            self.assertEqual(result["rows"][0]["shaft_dps"], 42)
            self.assertEqual(result["rows"][0]["motor_v1"], 8)
            self.assertEqual(result["rows"][0]["motor_v2"], -7.5)
            self.assertIsNone(result["rows"][0]["motor_v3"])
            self.assertEqual(result["rows"][1]["motor_v1"], 0)
            for key in ("raw_deg", "relative_deg", "height_in", "command_v", "shaft_dps", "motor_v2"):
                self.assertIsNone(result["rows"][1][key])
            self.assertEqual(scope.plot_data(root, "replay", selected_session="missing")["rows"], [])

    def test_plot_thinning_preserves_gaps_and_never_edits_csv(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            rows = [dict(time_ms=i*10, raw_deg=i, relative_deg=i, height_in=i,
                command_mv=4000, rotation_valid=True, reference_valid=True,
                gap_before=i in (0, 502)) for i in range(2400)]
            rows[1002]["rotation_valid"] = False
            self.make_plot_source(root, rows)
            original = (root / "samples.csv").read_bytes()
            data = scope.plot_data(root, "replay")
            self.assertEqual(data["total"], 2400)
            self.assertEqual(len(data["rows"]), 1200)
            self.assertEqual(data["rows"][0]["t_ms"], 0)
            self.assertEqual(data["rows"][-1]["t_ms"], 23990)
            self.assertTrue(any(r["gap_before"] and 5020 <= r["t_ms"] <= 5040 for r in data["rows"]))
            self.assertTrue(any(r["gaps"]["raw_deg"] and 10020 <= r["t_ms"] <= 10040 for r in data["rows"]))
            self.assertFalse(any(r["gaps"]["command_v"] for r in data["rows"]))
            self.assertEqual((root / "samples.csv").read_bytes(), original)

    def test_plot_confines_csv_symlinks(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            self.make_plot_source(root, [dict(time_ms=0)])
            (root / "samples.csv").unlink()
            (root / "samples.csv").symlink_to("/etc/passwd")
            self.assertEqual(scope.plot_data(root, "replay")["rows"], [])

    def test_busy_web_port_never_starts_a_second_collector(self):
        with mock.patch.object(scope, "ThreadingHTTPServer", side_effect=OSError("busy")), \
             mock.patch.object(scope.subprocess, "Popen") as start:
            with self.assertRaises(OSError):
                scope.main(["--port", "63605", "--no-browser"])
            start.assert_not_called()

    def test_recorder_details_keep_output_off_terminal(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory).resolve()
            server = mock.MagicMock()
            server.server_port = 1234
            server.__enter__.return_value = server
            server.handle_request.side_effect = KeyboardInterrupt
            with mock.patch.object(scope, "ThreadingHTTPServer", return_value=server), \
                 mock.patch.object(scope.subprocess, "Popen") as start, mock.patch.object(scope, "stop_child"):
                with self.assertRaises(KeyboardInterrupt):
                    scope.main(["--output", str(root), "--no-browser"])
                self.assertEqual(Path(start.call_args.kwargs["stdout"].name), root / "scope-recorder.log")
                self.assertEqual(start.call_args.kwargs["stderr"], subprocess.STDOUT)
            (root / "scope-recorder.log").write_bytes(b"prefix-not-served" + b"x"*8200 + b"tail")
            self.assertTrue(scope.status(root, "record")["recorder_log"])
            self.assertFalse(scope.status(root, "replay")["recorder_log"])
            handler = scope.handler_for(root, "record")
            instance = object.__new__(handler)
            instance.path = "/recorder-log"; instance.wfile = io.BytesIO()
            instance.send_response = mock.Mock(); instance.send_header = mock.Mock()
            instance.end_headers = mock.Mock()
            instance.do_GET()
            body = instance.wfile.getvalue()
            self.assertEqual(len(body), 8192)
            self.assertTrue(body.endswith(b"tail"))
            self.assertNotIn(b"prefix-not-served", body)


if __name__ == "__main__": unittest.main()
