#!/usr/bin/env python3
"""
artifact_sync.py -- export the dashboard data as documents for the private
claude.ai artifact that mirrors this dashboard (phone / off-lab viewing).

The artifact's database can only be written through Claude (ArtifactData tool),
so a scheduled Claude task runs this script, then sends the documents it lists.
Stdlib + PyYAML, runs on the host (reads the same files the local server reads).

    python3 dashboard/artifact_sync.py prepare
        Writes changed documents to OUT/docs/*.json and prints the ArtifactData
        batch entries for them ({"changed": N, "writes": [...]}), each pinned with
        the if_version this script expects (versions are tracked locally: only
        this sync writes the database, and every set bumps a version by one).
    python3 dashboard/artifact_sync.py commit
        Records the prepared documents as sent (call only after the batch succeeds).
    python3 dashboard/artifact_sync.py versions '{"dash/index": 7, ...}'
        Fixes the tracked versions after a batch was refused for a version
        mismatch (values from an ArtifactData list), then run prepare again.

Document layout:
    dash/plan                 plan.yaml
    dash/index                sync time + one summary per campaign (no runs); configs in
                              experiments/paired/ never launched appear as status 'queued'
    campaigns/<id>/runs/cNNN  CHUNK runs each (compact rows)
"""

import hashlib
import json
import os
import subprocess
import sys
import time
from pathlib import Path

import yaml

HERE = Path(__file__).parent
RESULTS = HERE.parent / 'results'
OUT = Path.home() / '.cache' / 'ic-dcpp-artifact-sync'
CHUNK = 100
STALE_AFTER = 30 * 60
CONTAINER = 'emlanding'
PLANNED = HERE.parent / 'experiments' / 'paired'  # campaign configs; unlaunched ones show as queued
RUN_KEYS = ('name', 'scenario', 'method', 'n_drones', 'rep', 'reps', 'state', 'phase',
            'attempt', 'started', 'ended', 'duration', 'metrics')


def _campaign_files():
    # results/_campaigns and results/<subdir>/_campaigns (e.g. results/pilot)
    files = list(RESULTS.glob('_campaigns/*.json')) + list(RESULTS.glob('*/_campaigns/*.json'))
    return sorted(files, key=lambda f: f.name, reverse=True)


def _alive(pid):
    # run_experiments.py runs inside the container: its pid is only visible there
    try:
        r = subprocess.run(['docker', 'exec', CONTAINER, 'kill', '-0', str(int(pid))],
                           capture_output=True, timeout=10)
        return r.returncode == 0
    except Exception:
        return None  # unknown: the page falls back to staleness


def _compact(r):
    row = {k: r.get(k) for k in RUN_KEYS}
    row['failure'] = [{k: f.get(k) for k in ('drone', 'delay', 'at_waypoint', 'at_progress') if f.get(k) is not None}
                      for f in (r.get('failure') or [])]
    row['reinspect'] = len(r.get('reinspect') or [])
    if r.get('error'):
        row['error'] = str(r['error'])[:160]
    return row


def _planned_campaigns(launched):
    """Campaign configs in experiments/paired/ never launched yet, expanded to queued runs."""
    try:
        sys.path.insert(0, str(HERE.parent))
        import run_experiments as rx  # stdlib + yaml at import time; no ROS
    except Exception as e:
        print(f'[artifact_sync] planned campaigns skipped: {e}', file=sys.stderr)
        return []
    out = []
    cwd = os.getcwd()
    os.chdir(HERE.parent)  # mission_dir / world_dir in the configs are relative to the repo
    try:
        for f in sorted(PLANNED.glob('*.yaml')):
            if f.stem in launched:
                continue
            try:
                runs = [dict(r, state='queued') for r in rx._status_entries(rx.load_configs(f))]
            except Exception as e:
                print(f'[artifact_sync] {f.name}: {e}', file=sys.stderr)
                continue
            if runs:
                out.append((f, runs))
    finally:
        os.chdir(cwd)
    return out


def build_docs():
    docs = {('dash', 'plan'): yaml.safe_load((HERE / 'plan.yaml').read_text())}
    index = []
    for f in _campaign_files():
        try:
            c = json.loads(f.read_text())
        except Exception:
            continue  # mid-write; next sync gets it
        runs = c.get('runs', [])
        meta = {k: c.get(k) for k in ('id', 'config', 'launch_mode', 'host', 'status',
                                      'started', 'ended', 'updated')}
        meta['dir'] = str(f.parent.parent.relative_to(RESULTS))
        meta['n_runs'] = len(runs)
        meta['n_done'] = sum(r.get('state') == 'done' for r in runs)
        meta['n_failed'] = sum(r.get('state') == 'failed' for r in runs)
        meta['chunks'] = (len(runs) + CHUNK - 1) // CHUNK
        meta['alive'] = _alive(c.get('pid')) if c.get('status') == 'running' else None
        index.append(meta)
        for k in range(meta['chunks']):
            docs[(f'campaigns/{c["id"]}/runs', f'c{k:03d}')] = {
                'i0': k * CHUNK, 'runs': [_compact(r) for r in runs[k * CHUNK:(k + 1) * CHUNK]]}
    launched = {Path(m['config'] or '').stem for m in index}
    for f, runs in _planned_campaigns(launched):
        cid = f'queued_{f.stem}'
        meta = {'id': cid, 'config': str(f.relative_to(HERE.parent)), 'launch_mode': 'full',
                'host': None, 'status': 'queued', 'started': None, 'ended': None, 'updated': None,
                'dir': None, 'n_runs': len(runs), 'n_done': 0, 'n_failed': 0,
                'chunks': (len(runs) + CHUNK - 1) // CHUNK, 'alive': None}
        index.append(meta)
        for k in range(meta['chunks']):
            docs[(f'campaigns/{cid}/runs', f'c{k:03d}')] = {
                'i0': k * CHUNK, 'runs': [_compact(r) for r in runs[k * CHUNK:(k + 1) * CHUNK]]}
    # 'synced' changes every call, so the index is always sent: it is the heartbeat
    docs[('dash', 'index')] = {'synced': time.time(), 'stale_after': STALE_AFTER, 'campaigns': index}
    return docs


def _digest(d):
    return hashlib.sha1(json.dumps(d, sort_keys=True).encode()).hexdigest()


def _load(name, default):
    f = OUT / name
    return json.loads(f.read_text()) if f.exists() else default


def prepare():
    sent = _load('sent.json', {})  # key -> {"h": digest, "v": version}
    docs_dir = OUT / 'docs'
    docs_dir.mkdir(parents=True, exist_ok=True)
    for old in docs_dir.glob('*.json'):
        old.unlink()
    writes, pending = [], {}
    for (coll, doc_id), body in build_docs().items():
        key = f'{coll}/{doc_id}'
        h = _digest(body)
        prev = sent.get(key, {})
        if prev.get('h') == h:
            continue
        path = docs_dir / (key.replace('/', '__') + '.json')
        path.write_text(json.dumps(body, separators=(',', ':')))
        w = {'op': 'set', 'collection': coll, 'doc_id': doc_id, 'file_path': str(path)}
        if prev.get('v'):
            w['if_version'] = prev['v']
        writes.append(w)
        pending[key] = h
    (OUT / 'pending.json').write_text(json.dumps(pending))
    print(json.dumps({'changed': len(writes), 'writes': writes}, indent=1))


def commit():
    sent = _load('sent.json', {})
    for key, h in _load('pending.json', {}).items():
        v = sent.get(key, {}).get('v')
        sent[key] = {'h': h, 'v': v + 1 if v else 1}
    (OUT / 'sent.json').write_text(json.dumps(sent))
    (OUT / 'pending.json').write_text('{}')
    print(f'committed, {len(sent)} documents tracked')


def set_versions(mapping):
    sent = _load('sent.json', {})
    for key, v in json.loads(mapping).items():
        sent.setdefault(key, {})['v'] = int(v)
        sent[key].pop('h', None)  # force a resend
    (OUT / 'sent.json').write_text(json.dumps(sent))
    print(f'versions updated for {len(json.loads(mapping))} documents')


if __name__ == '__main__':
    cmd = sys.argv[1] if len(sys.argv) > 1 else ''
    if cmd == 'prepare':
        prepare()
    elif cmd == 'commit':
        commit()
    elif cmd == 'versions' and len(sys.argv) == 3:
        set_versions(sys.argv[2])
    else:
        sys.exit(__doc__)
