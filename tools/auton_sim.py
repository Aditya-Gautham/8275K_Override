#!/usr/bin/env python3
"""Local-only autonomous simulator launcher. No USB/PROS uploads or firmware edits."""
from __future__ import annotations
import argparse
import hashlib
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import secrets
import subprocess
import sys
import threading
import webbrowser
from simulator_backend import backend_revision

SIM = Path(__file__).resolve().parent/'auton_sim'
sys.path.insert(0, str(SIM))
from runner import ROOT, execute, routines, validate, routine_options


def driver_status():
    """Check the USB inventory only. The focused browser reads live HID inputs."""
    vid, pid = 0x2888, 0x0503
    present = False
    if sys.platform == 'darwin':
        try:
            result = subprocess.run(['hidutil', 'list', '--ndjson', '--matching',
                                     json.dumps({'VendorID': vid, 'ProductID': pid})],
                                    capture_output=True, text=True, timeout=.45, check=True)
            present = any(line.lstrip().startswith('{') for line in result.stdout.splitlines())
        except (OSError, subprocess.SubprocessError):
            pass
    if not present:
        try:
            from serial.tools.list_ports import comports
            present = any((port.vid, port.pid) == (vid, pid) for port in comports())
        except (ImportError, OSError):
            pass  # No dependency on pyserial; Chrome checks HID independently.
    hint = 'V5 USB detected.' if present else 'No V5 detected yet. Keyboard available.'
    return {'service': '8275k-driver-v1', 'connected': present,
            'message': hint + ' Keep the Brain OFF. Focus Chrome and tap a V5 button to connect.'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--routine', default='elims')
    parser.add_argument('--preset', default='match', choices=['match','skills','sandbox'])
    parser.add_argument('--source', type=Path, default=ROOT/'src/autons.cpp', help='Trusted local C++ source')
    parser.add_argument('--port', type=int, default=8766)
    parser.add_argument('--no-browser', action='store_true')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--driver', action='store_true', help='Open Driver without running an autonomous simulation')
    mode.add_argument('--picker', action='store_true', help='Open the routine picker without running a default simulation')
    parser.add_argument('--headless', action='store_true', help='Generate runs/latest.json and exit')
    parser.add_argument('--settings', type=Path, help='JSON settings overrides')
    args = parser.parse_args()
    settings = {'preset': args.preset}
    if not args.headless:
        settings.update(robotCollisions='fixed', fitStart=True)
    if args.settings:
        settings.update(json.loads(args.settings.read_text()))
    settings = validate(routine_options(args.routine, settings))
    if (args.driver or args.picker) and args.headless:
        parser.error('Interactive workspaces cannot be combined with --headless')
    current = {}
    build = {}
    recent = {}
    profile_lock = threading.Lock()
    source = args.source.resolve()
    loaded_backend = backend_revision()

    def source_state():
        return {'sourceName': str(source), 'sourceSha256': hashlib.sha256(source.read_bytes()).hexdigest()}

    def prepare_route():
        print(f'Host simulation: {args.routine}. No robot connection.', flush=True)
        current['run'] = execute(source, args.routine, settings)
        recent[False] = current['run']
        print(f"Generated {len(current['run']['frames'])} frames. {len(current['run']['warnings'])} warnings.\n{SIM/'runs/latest.json'}", flush=True)

    if not (args.driver or args.picker):
        prepare_route()
    if args.headless:
        return
    token, lock = secrets.token_urlsafe(24), threading.Lock()

    class Handler(SimpleHTTPRequestHandler):
        def __init__(self, *a, **kw):
            super().__init__(*a, directory=str(SIM), **kw)

        def log_message(self, fmt, *a):
            if a and str(a[0]).startswith('POST'):
                super().log_message(fmt, *a)

        def end_headers(self):
            # Revalidate local modules after edits; avoid mixed old/new exports.
            if not self.path.startswith('/api/'):
                self.send_header('Cache-Control', 'no-cache')
            super().end_headers()

        def reply(self, value, code=200):
            data = json.dumps(value, separators=(',', ':')).encode()
            self.send_response(code)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if self.headers.get('Host') not in (f'127.0.0.1:{server.server_port}', f'localhost:{server.server_port}'):
                return self.send_error(403)
            if self.path == '/api/driver/status':
                return self.reply({**driver_status(), 'backendRevision': loaded_backend, 'sourceName': str(source)})
            if self.path == '/api/build':
                return self.reply(build)
            if self.path == '/api/source':
                try:
                    return self.reply(source_state())
                except OSError as error:
                    return self.reply({'error': str(error)}, 400)
            if self.path == '/api/driver/profile':
                from driver_profile import build_profile
                # Input never travels over HTTP. Export the robot's finite set of
                # button transitions and stick responses once, not on every frame.
                with profile_lock:
                    try:
                        profile = build_profile()
                    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
                        print(f'Driver profile unavailable: {error}', file=sys.stderr, flush=True)
                        return self.reply({'error': 'Could not compile driver profile. Check the VS Code task.'}, 503)
                return self.reply(profile)
            if self.path == '/api/session':
                # Driver and Auton share a server. Picking a routine must not
                # compile the default route, take its lock or replace latest.json.
                try:
                    choices = routines(source)
                    saved = source_state()
                except (OSError, ValueError) as error:
                    return self.reply({'error': str(error)}, 400)
                return self.reply({'token': token, 'routines': choices, 'routine': args.routine,
                                   'settings': settings, 'run': current.get('run'), 'savedSource': saved,
                                   'buildStatusSupported': True})
            if self.path == '/api/state':
                with lock:
                    if 'run' not in current:
                        try:
                            prepare_route()
                        except Exception as error:
                            return self.reply({'error': str(error)}, 500)
                return self.reply({'token': token, 'routines': routines(args.source), 'run': current['run']})
            if self.path == '/':
                self.path = '/web/index.html'
            # Do not serve generated executables, compiler cache, or arbitrary repo files.
            shared_geometry=('/physics.mjs','/field.mjs','/stacks.mjs','/interactions.mjs','/robot-geometry.mjs')
            if (not self.path.startswith(('/web/', '/node_modules/three/', '/node_modules/@dimforge/rapier3d-compat/', '/references/'))
                    and self.path.split('?', 1)[0] not in shared_geometry) or '..' in self.path:
                return self.send_error(404)
            return super().do_GET()

        def do_POST(self):
            if self.headers.get('Host') not in (f'127.0.0.1:{server.server_port}', f'localhost:{server.server_port}'):
                return self.send_error(403)
            if self.path != '/api/simulate' or self.headers.get('X-Sim-Token') != token:
                return self.send_error(403)
            if backend_revision() != loaded_backend:
                return self.reply({'error': 'The simulator backend changed on disk. Run the VS Code simulator task again to open an updated server.'}, 409)
            if not lock.acquire(blocking=False):
                return self.reply({'error': 'A simulation is already running'}, 409)
            build.update(active=True, phase='Reading saved source')
            try:
                length = int(self.headers.get('Content-Length', 0))
                if not 0 < length < 8192:
                    raise ValueError('Invalid request length')
                data = json.loads(self.rfile.read(length))
                if data['routine'] not in routines(source):
                    raise ValueError('Select a function from the configured source file')
                preview = data.get('preview', False)
                if type(preview) is not bool:
                    raise ValueError('Invalid preview mode')
                run = execute(source, data['routine'], data.get('settings', {}), preview=preview,
                              cached_run=recent.get(preview), progress=lambda phase: build.update(phase=phase))
                recent[preview] = run
                build.update(phase='Sending playback')
                current['run'] = run
                self.reply({'run': run})
            except subprocess.TimeoutExpired:
                self.reply({'error': f"Simulator timed out: {build['phase']}. Use Quick Preview to check the route without physics."}, 504)
            except Exception as error:
                self.reply({'error': str(error)}, 400)
            finally:
                build.update(active=False)
                lock.release()

    server = ThreadingHTTPServer(('127.0.0.1', args.port), Handler)
    url = f'http://127.0.0.1:{server.server_port}'
    if args.driver:
        url += '/#driver'
    print(f'{url} — Ctrl+C stops server. Local files/dependencies only.', flush=True)
    if not args.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == '__main__':
    try:
        main()
    except Exception as error:
        print(f'Simulator: {error}', file=sys.stderr)
        sys.exit(1)
