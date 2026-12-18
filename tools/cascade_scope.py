#!/usr/bin/env python3
"""Open Cascade Scope in Chrome: passive manual-calibration capture or replay.

No robot build, upload, pose reset, or motion command is available here. Ctrl-C
closes this localhost server and its own recorder subprocess only.
"""
import argparse
import csv
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import mimetypes
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import threading
from urllib.parse import parse_qs, quote, unquote, urlsplit

ROOT = Path(__file__).resolve().parents[1]

PAGE = Path(__file__).with_suffix(".html").read_text(encoding="utf-8")


def launch_plan(mode, output=None):
    """Return the only served directory and optional local child command."""
    root = Path(output or ROOT / "logs/cascade-tests").expanduser().resolve()
    command = [sys.executable, "-u", str(ROOT / "tools/collect_cascade_test.py"), "--output", str(root), "--no-browser"] if mode == "record" else None
    return root, command


def inside(root, path):
    root, path = root.resolve(), path.resolve()
    if path == root or root not in path.parents:
        raise ValueError("outside report directory")
    return path


def status(root, mode, child=None, selected_session=None, selected_chunk=None):
    result = dict(report_url=None,
                  live=mode == "record", revision=0,
                  message="Waiting for a saved run.", sessions=[], latest_session=None,
                  selected_session=None, selected_chunk=None, transport={},
                  captured_samples=0, missing_records=0, capture_status=None, data_gaps=False,
                  recorder_log=mode == "record" and (root / "scope-recorder.log").is_file())
    if mode == "record":
        try:
            transport = json.loads((root / "status.json").read_text())
            recorder = transport["message"]
            if not isinstance(transport, dict) or not isinstance(recorder, str):
                raise ValueError("invalid recorder status")
            result["transport"] = transport
        except (OSError, ValueError, KeyError, TypeError, AttributeError):
            recorder = "Starting the recorder."
        result["message"] = recorder
    try:
        catalog = json.loads((root / "sessions.json").read_text())
        result["latest_session"] = catalog.get("latest_session")
        result["sessions"] = [{"id": item["id"], "number": item["number"], "source": item.get("source"),
            "chunks": [{"run": c["run"], "status": c["status"]} for c in item["chunks"]]}
            for item in catalog["sessions"]]
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        catalog = None
    try:
        if catalog is not None:
            wanted = selected_session or catalog.get("latest_session")
            session = next((s for s in catalog["sessions"] if s["id"] == wanted), None)
            if not session or not session["chunks"]: raise ValueError("Program run unavailable")
            chunks = session["chunks"]
            chunk = next((c for c in chunks if str(c["run"]) == selected_chunk), None) if selected_chunk else max(chunks, key=lambda c: c["run"])
            if not chunk: raise ValueError("Section unavailable")
            result.update(selected_session=session["id"], selected_chunk=chunk["run"])
            report = inside(root, Path(chunk["report"]))
        else:
            latest = json.loads((root / "latest.json").read_text())
            report = inside(root, Path(latest["report"]))
        info = json.loads((report.parent / "run.json").read_text())
        if not report.is_file(): raise ValueError("report not ready")
        if catalog is None:
            # Older replay exports predate the session catalog.
            session_id, chunk_id = info.get("session", report.parent.name), info.get("run", 1)
            if (selected_session and selected_session != session_id) or (selected_chunk and selected_chunk != str(chunk_id)):
                raise ValueError("Section unavailable")
            result.update(latest_session=session_id, selected_session=session_id, selected_chunk=chunk_id,
                          sessions=[dict(id=session_id, number=1, source=info.get("source"),
                                         chunks=[dict(run=chunk_id, status=info.get("status"))])])
        metadata = info.get("metadata") or {}
        result.update(report_url="/files/" + quote(report.relative_to(root.resolve()).as_posix()),
                      revision=report.stat().st_mtime_ns,
                      captured_samples=info.get("captured_samples", 0),
                      missing_records=len(info.get("missing_ids", [])),
                      capture_status=info.get("status", "INCOMPLETE"),
                      data_gaps=bool(info.get("missing_ids") or info.get("gap_before_ids") or
                                     info.get("unexpected_ids") or info.get("conflicting_ids") or
                                     (info.get("end") or {}).get("dropped")),
                      source=info.get("source"), calibration_valid=metadata.get("calibration_valid") is True,
                      motor_ports=metadata.get("motor_ports"), breakaway=info.get("breakaway"))
        latest = info.get("latest_sample")
        if isinstance(latest, dict):
            result["latest_sample"] = latest
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        if selected_session or selected_chunk:
            result["message"] = "Selected recording is unavailable."
    if child is not None:
        code = child.poll()
        if code is not None:
            result["transport"] = dict(result["transport"], state="stopped")
            result["message"] = f"Recorder stopped (exit {code})."
    return result


def plot_data(root, mode, child=None, selected_session=None, selected_chunk=None):
    """Compact read-only chart data; never interpolate over missing/invalid data.

    Thinning is for display only. Original samples.csv remains full resolution.
    """
    selected = status(root, mode, child, selected_session, selected_chunk)
    result = {"rows": [], "total": 0}
    if not selected["report_url"]:
        return result

    def number(value):
        try:
            value = float(value)
            return value if math.isfinite(value) else None
        except (TypeError, ValueError):
            return None

    def valid(value):
        return str(value).lower() in {"true", "1"}

    series_keys = ("raw_deg", "relative_deg", "height_in", "shaft_dps", "command_v", "motor_v1", "motor_v2", "motor_v3")
    rows, pending_gap, previous_t = [], True, None
    try:
        report = inside(root, root / unquote(selected["report_url"][len("/files/"):]))
        path = inside(root, report.parent / "samples.csv")
        voltages = {}
        try:
            with inside(root, report.parent / "motors.csv").open(newline="") as motors:
                for row in csv.DictReader(motors):
                    index = row.get("motor_index")
                    mv = number(row.get("mv"))
                    if index in {"1", "2", "3"} and mv is not None and valid(row.get("connected")):
                        voltages.setdefault(row.get("record_id"), {})["motor_v" + index] = mv / 1000
        except (OSError, ValueError, TypeError, csv.Error):
            pass # Missing motor diagnostics never hide healthy shaft data.
        with path.open(newline="") as stream:
            for sample in csv.DictReader(stream):
                # Use absolute robot timestamps where available, not arrival time.
                t = number(sample.get("time_ms"))
                if t is None:
                    t = number(sample.get("t_ms"))
                if t is None:
                    pending_gap = True
                    continue
                raw = number(sample.get("raw_deg")) if valid(sample.get("rotation_valid")) else None
                reference = valid(sample.get("reference_valid")) and valid(sample.get("rotation_valid"))
                command = number(sample.get("command_mv"))
                measured = voltages.get(sample.get("record_id"), {})
                rows.append(dict(t_ms=t, raw_deg=raw,
                    relative_deg=number(sample.get("relative_deg")) if reference else None,
                    height_in=number(sample.get("height_in")) if reference else None,
                    shaft_dps=number(sample.get("shaft_velocity_dps")) if reference else None,
                    command_v=command / 1000 if command is not None else None,
                    motor_v1=measured.get("motor_v1"), motor_v2=measured.get("motor_v2"), motor_v3=measured.get("motor_v3"),
                    gap_before=pending_gap or valid(sample.get("gap_before")) or
                        (previous_t is not None and (t <= previous_t or t - previous_t > 100))))
                pending_gap, previous_t = False, t
    except (OSError, ValueError, TypeError, csv.Error):
        return result
    result["total"] = len(rows)
    if len(rows) <= 1200:
        result["rows"] = rows
        return result
    previous = -1
    for n in range(1200):
        index = round(n * (len(rows) - 1) / 1199)
        row = rows[index].copy()
        # If thinning skipped a gap or an invalid reading, break the lines.
        interval = rows[previous + 1:index + 1]
        row["gap_before"] = any(r["gap_before"] for r in interval)
        row["gaps"] = {key: any(r[key] is None for r in interval) for key in series_keys}
        result["rows"].append(row)
        previous = index
    return result


def handler_for(root, mode, child=None):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_): pass

        def do_GET(self):
            url = urlsplit(self.path)
            route = unquote(url.path)
            if route == "/":
                body, kind = PAGE.replace("__MODE__", mode).encode(), "text/html; charset=utf-8"
            elif route in {"/status", "/plot-data"}:
                query = parse_qs(url.query)
                getter = status if route == "/status" else plot_data
                body, kind = json.dumps(getter(root, mode, child,
                    query.get("session", [None])[0], query.get("chunk", [None])[0])).encode(), "application/json"
            elif route == "/recorder-log" and mode == "record":
                try:
                    with inside(root, root / "scope-recorder.log").open("rb") as log:
                        log.seek(max(0, log.seek(0, os.SEEK_END)-8192))
                        body = log.read(8192)
                    kind = "text/plain; charset=utf-8"
                except (OSError, ValueError):
                    self.send_error(404); return
            elif route.startswith("/files/"):
                try:
                    path = inside(root, root / route[len("/files/"):])
                    if path.suffix not in {".html", ".csv", ".json"} or not path.is_file():
                        raise ValueError("not a report asset")
                    body, kind = path.read_bytes(), mimetypes.guess_type(path.name)[0] or "application/octet-stream"
                except (OSError, ValueError):
                    self.send_error(404); return
            else:
                self.send_error(404); return
            self.send_response(200)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass # The browser closed or interrupted a read.
    return Handler


def open_chrome(url):
    if sys.platform == "darwin":
        command = ["open", "-a", "Google Chrome", url]
    else:
        chrome = next((p for name in ("google-chrome", "google-chrome-stable", "chrome", "chromium") if (p := shutil.which(name))), None)
        if not chrome:
            print("Chrome was not found. Open this address in Chrome: " + url, flush=True)
            return False
        command = [chrome, url]
    try:
        subprocess.run(command, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, timeout=10)
        return True
    except (OSError, subprocess.SubprocessError):
        print("Could not open Chrome automatically. Open: " + url, flush=True)
        return False


def stop_child(child):
    if child is None or child.poll() is not None: return
    for sig, timeout in ((signal.SIGINT, 3), (signal.SIGTERM, 2), (signal.SIGKILL, 2)):
        try:
            if os.name == "posix": os.killpg(child.pid, sig)
            else: child.terminate()
            child.wait(timeout=timeout)
            return
        except ProcessLookupError: return
        except subprocess.TimeoutExpired: continue


def argument_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("record", "replay"), default="record")
    parser.add_argument("--output", type=Path, help="Capture directory")
    parser.add_argument("--no-browser", action="store_true")
    parser.add_argument("--port", type=int, default=0, help="Local web port; 0 chooses an available port")
    return parser


def main(argv=None):
    args = argument_parser().parse_args(argv)
    root, command = launch_plan(args.mode, args.output)
    child = None
    stopped = threading.Event()
    old_signals = {}
    try:
        # Reserve the URL before starting a serial reader. A second launch on a
        # busy port must not briefly compete with the existing capture process.
        with ThreadingHTTPServer(("127.0.0.1", args.port), handler_for(root, args.mode)) as server:
            if command:
                root.mkdir(parents=True, exist_ok=True)
                with (root / "scope-recorder.log").open("ab") as log:
                    child = subprocess.Popen(command, cwd=ROOT, start_new_session=os.name == "posix",
                                             stdout=log, stderr=subprocess.STDOUT)
                server.RequestHandlerClass = handler_for(root, args.mode, child)
            server.timeout = .5
            for sig in (signal.SIGINT, signal.SIGTERM):
                old_signals[sig] = signal.signal(sig, lambda *_: stopped.set())
            url = f"http://127.0.0.1:{server.server_port}/"
            print(f"Cascade Scope: {url}", flush=True)
            if not args.no_browser: open_chrome(url)
            while not stopped.is_set(): server.handle_request()
    finally:
        stop_child(child)
        for sig, previous in old_signals.items(): signal.signal(sig, previous)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
