#!/usr/bin/env python3
"""Local-only autonomous simulator launcher. No USB/PROS uploads or firmware edits."""
from __future__ import annotations
import argparse
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import secrets
import sys
import threading
import webbrowser

SIM = Path(__file__).resolve().parent/'auton_sim'
sys.path.insert(0, str(SIM))
from runner import ROOT, execute, routines, validate, routine_options


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--routine', default='elims')
    parser.add_argument('--preset', default='match', choices=['match','skills','sandbox'])
    parser.add_argument('--source', type=Path, default=ROOT/'src/autons.cpp', help='Trusted local C++ source')
    parser.add_argument('--port', type=int, default=8766)
    parser.add_argument('--no-browser', action='store_true')
    parser.add_argument('--headless', action='store_true', help='Generate runs/latest.json and exit')
    parser.add_argument('--settings', type=Path, help='JSON settings overrides')
    args = parser.parse_args()
    settings = {'preset': args.preset}
    if args.settings:
        settings.update(json.loads(args.settings.read_text()))
    settings = validate(routine_options(args.routine, settings))
    print(f'Host simulation: {args.routine}. No robot connection.', flush=True)
    current = {'run': execute(args.source, args.routine, settings)}
    print(f"Generated {len(current['run']['frames'])} frames. {len(current['run']['warnings'])} warnings.\n{SIM/'runs/latest.json'}", flush=True)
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
            if self.path == '/api/state':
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
            if not lock.acquire(blocking=False):
                return self.reply({'error': 'A simulation is already running'}, 409)
            try:
                length = int(self.headers.get('Content-Length', 0))
                if not 0 < length < 8192:
                    raise ValueError('Invalid request length')
                data = json.loads(self.rfile.read(length))
                if data['routine'] not in routines(args.source):
                    raise ValueError('Select a function from the configured source file')
                run = execute(args.source, data['routine'], data.get('settings', {}))
                current['run'] = run
                self.reply({'run': run})
            except Exception as error:
                self.reply({'error': str(error)}, 400)
            finally:
                lock.release()

    server = ThreadingHTTPServer(('127.0.0.1', args.port), Handler)
    url = f'http://127.0.0.1:{server.server_port}'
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
