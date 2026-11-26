#!/usr/bin/env python3
"""
server.py -- local dashboard for the IC-DCPP revision (plan steps + simulation runs).

Stdlib only. Run inside the emlanding container (network_mode host):

    python3 dashboard/server.py                 # http://localhost:8765
    python3 dashboard/server.py --port 9000 --results-dir results

Endpoints:
    /                       dashboard page (index.html, polls the API every 5 s)
    /api/plan               dashboard/plan.yaml as JSON
    /api/campaigns          every results/_campaigns/*.json, newest first, with liveness
    /results/<run>/<file>   files inside the results dir (e.g. trajectory.png)
"""

import argparse
import json
import mimetypes
import os
from http.server import HTTPServer, SimpleHTTPRequestHandler
from pathlib import Path

import yaml

HERE = Path(__file__).parent
STALE_AFTER = 30 * 60  # s without updates before a "running" campaign is flagged


def _pid_alive(pid) -> bool:
    try:
        os.kill(int(pid), 0)
        return True
    except PermissionError:
        return True
    except Exception:
        return False


def load_campaigns(results_dir: Path) -> list:
    out = []
    for f in sorted((results_dir / '_campaigns').glob('*.json'), reverse=True):
        try:
            c = json.loads(f.read_text())
        except Exception:
            continue  # mid-write or corrupt; next poll will get it
        if c.get('status') == 'running':
            c['alive'] = _pid_alive(c.get('pid'))
        out.append(c)
    return out


def make_handler(results_dir: Path):
    class Handler(SimpleHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _json(self, obj):
            body = json.dumps(obj).encode()
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _file(self, path: Path):
            if not path.is_file():
                return self.send_error(404)
            body = path.read_bytes()
            self.send_response(200)
            self.send_header('Content-Type', mimetypes.guess_type(path.name)[0] or 'application/octet-stream')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            route = self.path.split('?')[0]
            if route in ('/', '/index.html'):
                return self._file(HERE / 'index.html')
            if route == '/api/plan':
                return self._json(yaml.safe_load((HERE / 'plan.yaml').read_text()))
            if route == '/api/campaigns':
                return self._json({'stale_after': STALE_AFTER,
                                   'campaigns': load_campaigns(results_dir)})
            if route.startswith('/results/'):
                target = (results_dir / route[len('/results/'):]).resolve()
                if results_dir.resolve() in target.parents:
                    return self._file(target)
            self.send_error(404)

    return Handler


def main() -> None:
    p = argparse.ArgumentParser(description='IC-DCPP dashboard')
    p.add_argument('--host', default='127.0.0.1',
                   help='bind address (default 127.0.0.1; 0.0.0.0 exposes it on the LAN)')
    p.add_argument('--port', type=int, default=8765)
    p.add_argument('--results-dir', type=Path, default=HERE.parent / 'results')
    args = p.parse_args()
    srv = HTTPServer((args.host, args.port), make_handler(args.results_dir))
    print(f'[dashboard] http://{args.host}:{args.port}  (results: {args.results_dir})', flush=True)
    srv.serve_forever()


if __name__ == '__main__':
    main()
