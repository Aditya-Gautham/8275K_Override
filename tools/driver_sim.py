#!/usr/bin/env python3
"""Open Driver or Auton in one local VS Code simulator. Never starts a robot program."""
import argparse
from http.client import HTTPConnection, HTTPException
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time
import webbrowser
from simulator_backend import backend_revision

SERVER = Path(__file__).resolve().with_name("auton_sim.py")
DEFAULT_SOURCE = str((SERVER.parents[1] / "src/autons.cpp").resolve())
HOST = "127.0.0.1"
PORT = 8767


def probe(port):
    """Return None only for a free port. Never follow redirects or open another app."""
    conn = HTTPConnection(HOST, port, timeout=1)
    try:
        conn.request("GET", "/api/driver/status")
        response = conn.getresponse()
        if response.status == 200:
            status = json.loads(response.read(8192))
            if (isinstance(status, dict) and status.get("service") == "8275k-driver-v1"
                    and isinstance(status.get("message"), str)
                    and isinstance(status.get("connected"), bool)):
                return status
    except ConnectionRefusedError:
        return None
    except (OSError, HTTPException, ValueError):
        pass
    finally:
        conn.close()
    raise RuntimeError(f"Port {port} is busy or unresponsive. No other program was stopped.")


def open_driver(url):
    if sys.platform == "darwin":
        try:
            subprocess.run(["open", "-a", "Google Chrome", url], check=True,
                           stderr=subprocess.DEVNULL, timeout=10)
            return
        except (OSError, subprocess.SubprocessError):
            pass
    if not webbrowser.open_new_tab(url):
        print("Open this link in Chrome:", url)


def server_env():
    """GUI-launched VS Code on macOS may not inherit a shell's Homebrew PATH."""
    env = os.environ.copy()
    if sys.platform == "darwin" and not shutil.which("node"):
        node = shutil.which("node", path="/opt/homebrew/bin:/usr/local/bin")
        if node:
            env["PATH"] = os.pathsep.join([env.get("PATH") or os.defpath, str(Path(node).parent)])
    return env


def compatible_backend(status, revision):
    return status.get('backendRevision') == revision and status.get('sourceName') == DEFAULT_SOURCE


def select_backend(port, revision):
    for candidate in range(port, min(port + 8, 65536)):
        try:
            status = probe(candidate)
        except RuntimeError:
            if candidate == port:
                raise  # Do not silently ignore a conflict with a different app.
            continue
        if status is None or compatible_backend(status, revision):
            return candidate, status
    raise RuntimeError(f"No current simulator or free port near {port}. Stop an older simulator task and try again.")


def launch(port, browser, *, auton=False):
    mode = "Auton" if auton else "Driver"
    child = None
    try:
        revision = backend_revision()
        requested_port = port
        port, status = select_backend(port, revision)
        if port != requested_port:
            print(f"Port {requested_port} is running a different simulator backend or source. Using {port} without stopping it.", flush=True)
        if status is None:
            print(f"Starting {mode} Simulator…", flush=True)
            # Both entry points defer compilation until a routine is selected.
            entry = "--picker" if auton else "--driver"
            child = subprocess.Popen([sys.executable, "-u", str(SERVER), entry,
                                      "--no-browser", "--port", str(port)], cwd=SERVER.parents[1],
                                     env=server_env())
            deadline = time.monotonic() + 90
            while status is None:
                if child.poll() is not None:
                    raise RuntimeError("Simulator exited before startup. See the error above.")
                if time.monotonic() >= deadline:
                    raise RuntimeError("Simulator did not start within 90 seconds.")
                time.sleep(.15)
                status = probe(port)
            if not compatible_backend(status, revision):
                raise RuntimeError("Simulator backend changed during startup. Run the task again.")
        else:
            print("Reusing the running simulator.", flush=True)
        url = f"http://{HOST}:{port}/" + ("" if auton else "#driver")
        if auton:
            print("Choose a routine and click Simulate. No controller or robot is required.", flush=True)
        else:
            print(status["message"], flush=True)
        print(f"{mode} Simulator:", url, flush=True)
        if browser:
            open_driver(url)
        if child is None:
            return 0  # Reopened a running simulator; its original task still owns it.
        print("Keep this task running. Ctrl+C stops the simulator.", flush=True)
        return child.wait()
    finally:
        if child is not None and child.poll() is None:
            child.terminate()
            try:
                child.wait(timeout=4)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()


def interrupt(*_):
    raise KeyboardInterrupt


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--auton", action="store_true", help="Open the autonomous simulator instead of Driver.")
    parser.add_argument("--port", type=int, default=PORT)
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("port must be between 1 and 65535")
    signal.signal(signal.SIGTERM, interrupt)
    try:
        sys.exit(launch(args.port, not args.no_browser, auton=args.auton))
    except KeyboardInterrupt:
        pass
    except (RuntimeError, OSError) as exc:
        sys.exit(f"8275K Simulator: {exc}")
