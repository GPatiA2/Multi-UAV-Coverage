"""
run_status.py -- lightweight per-run status logging for the dashboard.

run_experiments.py creates one CampaignTracker per launch. The tracker keeps
results/_campaigns/<id>.json up to date (atomic rewrite on every transition),
which dashboard/server.py reads. Every public call swallows its own errors:
status logging must never break a batch.
"""

import json
import math
import os
import socket
import time
from pathlib import Path
from typing import List, Optional

_current: Optional['CampaignTracker'] = None


def _scalar(v):
    """Reduce a metric value to a JSON number (mean of (mean, std) tuples), else None."""
    if isinstance(v, (tuple, list)) and v:
        v = v[0]
    if isinstance(v, bool):
        return None
    if isinstance(v, (int, float)) and math.isfinite(v):
        return float(v)
    return None


class CampaignTracker:
    def __init__(self, results_root: Path, config_path: Path, runs: List[dict],
                 mode: str = 'full'):
        stamp = time.strftime('%Y%m%d-%H%M%S')
        self.path = Path(results_root) / '_campaigns' / f'{stamp}_{Path(config_path).stem}.json'
        self.state = {
            'id': self.path.stem,
            'config': str(config_path),
            'launch_mode': mode,
            'host': socket.gethostname(),
            'pid': os.getpid(),
            'status': 'running',
            'started': time.time(),
            'ended': None,
            'updated': time.time(),
            'runs': [dict(r, state='queued', phase=None, attempt=0, started=None,
                          ended=None, duration=None, metrics={}, error=None)
                     for r in runs],
        }
        self._write()

    def _write(self) -> None:
        try:
            self.state['updated'] = time.time()
            self.path.parent.mkdir(parents=True, exist_ok=True)
            tmp = self.path.with_suffix('.json.tmp')
            tmp.write_text(json.dumps(self.state, indent=1))
            os.replace(tmp, self.path)
        except Exception as e:  # never break the batch
            print(f'  [status] could not write {self.path}: {e}', flush=True)

    def _run(self, idx: int) -> Optional[dict]:
        runs = self.state['runs']
        return runs[idx] if 0 <= idx < len(runs) else None

    def start(self, idx: int) -> None:
        r = self._run(idx)
        if r is None:
            return
        self._idx = idx
        r.update(state='running', phase='starting', started=time.time(), ended=None,
                 attempt=r['attempt'] + 1)
        self._write()

    def phase(self, name: str) -> None:
        r = self._run(getattr(self, '_idx', -1))
        if r is not None and r['state'] == 'running':
            r['phase'] = name
            self._write()

    def finish(self, idx: int, ok: bool, metrics: Optional[dict] = None,
               error: Optional[str] = None) -> None:
        r = self._run(idx)
        if r is None:
            return
        now = time.time()
        r.update(state='done' if ok else 'failed', phase=None, ended=now,
                 duration=now - (r['started'] or now), error=error)
        if metrics:
            r['metrics'] = {k: _scalar(v) for k, v in metrics.items()
                            if _scalar(v) is not None}
        self._write()

    def close(self, status: str = 'finished') -> None:
        for r in self.state['runs']:
            if r['state'] == 'running':
                r.update(state='failed', phase=None, ended=time.time(), error=status)
        self.state.update(status=status, ended=time.time())
        self._write()


def open_campaign(*args, **kwargs) -> Optional[CampaignTracker]:
    global _current
    try:
        _current = CampaignTracker(*args, **kwargs)
    except Exception as e:
        print(f'  [status] tracker disabled: {e}', flush=True)
        _current = None
    return _current


def phase(name: str) -> None:
    """Mark the phase of the current run (no-op without an open campaign)."""
    if _current is not None:
        try:
            _current.phase(name)
        except Exception:
            pass
