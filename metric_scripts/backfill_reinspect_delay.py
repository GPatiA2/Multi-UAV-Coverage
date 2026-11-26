#!/usr/bin/env python3
"""
backfill_reinspect_delay.py
───────────────────────────
Two targeted fixes for centralized run metrics.yaml files:

1. Panel-failure centralized (run_multi_panel_failure, all 20 centralized runs):
   Compute `reinspect_delay` — the mean PAUSE→EXECUTE gap per anomaly cycle —
   and write it to each run's metrics.yaml.  The injection timestamp is never
   on any ROS topic (mission_executor.py fires an internal Python timer), so
   this PAUSE→EXECUTE gap is the only bag-observable dispatch latency.

2. Compound-failure centralized null-reassignment runs (3 runs in
   run_drone_panel_failure): the `reassignment` field is null because
   the failed-drone identity was not passed when metrics were originally
   computed.  Re-read the bag with the correct failed drone and write the
   correct value.
"""

import sys
import glob
import yaml
from pathlib import Path

SCRIPT_DIR = Path(__file__).parent
sys.path.insert(0, str(SCRIPT_DIR))

import evaluate_metrics as em

RESULTS = SCRIPT_DIR.parent / 'results' / 'used'


# ── helpers ────────────────────────────────────────────────────────────────

def _drones_from_yaml(run_dir: Path):
    """Return sorted drone namespace list from any tmp*.yaml payload."""
    for f in run_dir.glob('tmp*.yaml'):
        try:
            d = yaml.safe_load(f.read_text())
            uavs = d.get('uavList') or []
            if uavs:
                return sorted(str(u) for u in uavs)
        except Exception:
            continue
    return None


def _failed_drone_from_yaml(run_dir: Path):
    """Return the failed drone namespace from the payload's failure_injection key."""
    for f in run_dir.glob('tmp*.yaml'):
        try:
            d = yaml.safe_load(f.read_text())
            fi = d.get('failure_injection')
            if fi and isinstance(fi, dict):
                return next(iter(fi))   # first (and only) key is the drone name
        except Exception:
            continue
    return None


def _read_bag(run_dir: Path, drones):
    bag_dir = run_dir / 'bag'
    if not bag_dir.exists():
        return None
    return em.read_bag(bag_dir, drones)


def _update_yaml(metrics_path: Path, updates: dict):
    data = yaml.safe_load(metrics_path.read_text()) or {}
    data.update(updates)
    metrics_path.write_text(
        yaml.dump(data, default_flow_style=False, sort_keys=False, allow_unicode=True)
    )


# ── task 1: panel-failure centralized reinspect_delay ──────────────────────

def backfill_panel_reinspect():
    pattern = str(RESULTS / 'run_multi_panel_failure' /
                  'multi_panel_failure_runs_*_centralized_r*')
    run_dirs = sorted(Path(d) for d in glob.glob(pattern))

    print(f'Panel-failure centralized: {len(run_dirs)} runs')
    ok = skipped = 0

    for run_dir in run_dirs:
        metrics_path = run_dir / 'metrics.yaml'
        if not metrics_path.exists():
            print(f'  SKIP (no metrics.yaml): {run_dir.name}')
            skipped += 1
            continue

        existing = yaml.safe_load(metrics_path.read_text()) or {}
        if existing.get('reinspect_delay') is not None:
            print(f'  SKIP (already set {existing["reinspect_delay"]:.4f}s): {run_dir.name}')
            skipped += 1
            continue

        drones = _drones_from_yaml(run_dir)
        if not drones:
            print(f'  SKIP (no drone list): {run_dir.name}')
            skipped += 1
            continue

        records = _read_bag(run_dir, drones)
        if records is None:
            print(f'  SKIP (no bag): {run_dir.name}')
            skipped += 1
            continue

        delay = em.time_to_reinspect_centralized(records)
        if delay is None:
            print(f'  WARN (no PAUSE→EXECUTE pairs found): {run_dir.name}')
            skipped += 1
            continue

        _update_yaml(metrics_path, {'reinspect_delay': delay})
        print(f'  OK  reinspect_delay={delay:.4f}s  {run_dir.name}')
        ok += 1

    print(f'Panel reinspect: {ok} updated, {skipped} skipped\n')


# ── task 2: compound-failure centralized null reassignment ──────────────────

def backfill_compound_reassignment():
    pattern = str(RESULTS / 'run_drone_panel_failure' /
                  'multi_panel_drone_failure_*_centralized_r*')
    run_dirs = sorted(Path(d) for d in glob.glob(pattern)
                      if '_old_null' not in str(d))

    null_dirs = []
    for run_dir in run_dirs:
        metrics_path = run_dir / 'metrics.yaml'
        if not metrics_path.exists():
            continue
        m = yaml.safe_load(metrics_path.read_text()) or {}
        if m.get('reassignment') is None:
            null_dirs.append(run_dir)

    print(f'Compound-failure centralized null reassignment: {len(null_dirs)} runs')
    ok = skipped = 0

    for run_dir in null_dirs:
        metrics_path = run_dir / 'metrics.yaml'

        drones = _drones_from_yaml(run_dir)
        failed = _failed_drone_from_yaml(run_dir)
        if not drones or not failed:
            print(f'  SKIP (could not determine drones/failed): {run_dir.name}')
            skipped += 1
            continue

        records = _read_bag(run_dir, drones)
        if records is None:
            print(f'  SKIP (no bag): {run_dir.name}')
            skipped += 1
            continue

        ttr = em.time_to_reassignment(records, failed)
        if ttr is None:
            print(f'  WARN (STOP→EXECUTE not found for {failed}): {run_dir.name}')
            skipped += 1
            continue

        _update_yaml(metrics_path, {'reassignment': ttr})
        print(f'  OK  reassignment={ttr:.4f}s  (failed={failed})  {run_dir.name}')
        ok += 1

    print(f'Compound reassignment: {ok} updated, {skipped} skipped\n')


# ── main ───────────────────────────────────────────────────────────────────

if __name__ == '__main__':
    backfill_panel_reinspect()
    backfill_compound_reassignment()
