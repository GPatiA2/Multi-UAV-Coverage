#!/usr/bin/env python3
"""
compute_perdrone_metrics.py -- per-drone distance & waypoint metrics across all result runs.

For each (scenario, drone-count, architecture) group, reports:
  - best makespan       (minimum across repetitions, seconds)
  - per-drone distance  (mean ± std across repetitions, metres)
  - per-drone waypoints (mean ± std assigned waypoints across repetitions)

Usage
-----
    python3 metric_scripts/compute_perdrone_metrics.py
    python3 metric_scripts/compute_perdrone_metrics.py --results-dir results/run_0_failures
    python3 metric_scripts/compute_perdrone_metrics.py --csv out.csv
"""

__authors__ = 'Guillermo GP-Lenza'
__license__ = 'BSD-3-Clause'

import argparse
import csv
import re
import sys
from collections import defaultdict
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np

SCRIPT_DIR = Path(__file__).parent
PROJECT_DIR = SCRIPT_DIR.parent
RESULTS_ROOT = PROJECT_DIR / 'results' / 'used'

# Regex that matches the slug portion of each run directory.
# Examples:
#   No_Fail_Run_No_Fail_Run_count2_centralized_r1
#   FailRun_FailRun_count3_decentralized_r2
#   multi_drone_failure_multi_drone_failure_count3_r4
_RUN_RE = re.compile(
    r'^(?P<prefix>.+)_count(?P<count>\d+)'
    r'(?:_(?P<arch>centralized|decentralized))?'
    r'_r(?P<rep>\d+)$'
)


# ---------------------------------------------------------------------------
# Directory discovery
# ---------------------------------------------------------------------------

def _parse_run_dir(path: Path) -> Optional[dict]:
    """Return parsed fields for a run directory, or None if the name doesn't match."""
    m = _RUN_RE.match(path.name)
    if not m:
        return None
    bag_dir = path / 'bag'
    if not bag_dir.exists() or not (bag_dir / 'metadata.yaml').exists():
        return None
    return {
        'path':     path,
        'bag':      bag_dir,
        'scenario': path.parent.name,     # e.g. run_0_failures
        'prefix':   m.group('prefix'),    # doubled slug, e.g. No_Fail_Run_No_Fail_Run
        'count':    int(m.group('count')),
        'arch':     m.group('arch') or 'unknown',
        'rep':      int(m.group('rep')),
    }


def discover_runs(roots: List[Path]) -> List[dict]:
    runs = []
    for root in roots:
        if not root.is_dir():
            continue
        # Two-level: root itself may be a scenario dir, or contain scenario dirs.
        candidates = list(root.iterdir())
        for p in candidates:
            if p.is_dir():
                info = _parse_run_dir(p)
                if info:
                    runs.append(info)
                else:
                    # one level deeper (root is the results/ parent)
                    for q in p.iterdir():
                        if q.is_dir():
                            info2 = _parse_run_dir(q)
                            if info2:
                                runs.append(info2)
    return runs


# ---------------------------------------------------------------------------
# Bag reading (delegate to evaluate_metrics machinery)
# ---------------------------------------------------------------------------

def _load_em():
    """Import evaluate_metrics lazily so import errors surface clearly."""
    sys.path.insert(0, str(SCRIPT_DIR))
    import evaluate_metrics as em
    return em


def read_run(bag: Path, count: int, em) -> Optional[Dict]:
    """
    Read one bag and return per-drone distances and waypoint counts.
    Returns None if the bag cannot be read or yields no pose data.
    """
    drones = [f'drone{i}' for i in range(count)]
    try:
        records = em.read_bag(bag, drones)
    except Exception as exc:
        print(f'  [warn] could not read {bag}: {exc}', file=sys.stderr)
        return None

    if not any(r.poses for r in records.values()):
        print(f'  [warn] no pose data in {bag}', file=sys.stderr)
        return None

    ms = em.makespan(records)
    distances = {ns: em.path_length(r.poses) for ns, r in records.items()}
    waypoints = {ns: len(r.planned_waypoints) for ns, r in records.items()}

    return {'makespan': ms, 'distances': distances, 'waypoints': waypoints}


# ---------------------------------------------------------------------------
# Aggregation
# ---------------------------------------------------------------------------

GroupKey = Tuple[str, int, str]  # (scenario, count, arch)


def aggregate(runs: List[dict], em) -> Dict[GroupKey, dict]:
    """
    Group runs and compute aggregate statistics.
    Returns a dict keyed by (scenario, count, arch) with aggregated results.
    """
    raw: Dict[GroupKey, List[dict]] = defaultdict(list)

    total = len(runs)
    for i, run in enumerate(runs):
        print(f'  [{i+1}/{total}] reading {run["scenario"]}/{run["path"].name} ...', flush=True)
        result = read_run(run['bag'], run['count'], em)
        if result is None:
            continue
        key: GroupKey = (run['scenario'], run['count'], run['arch'])
        raw[key].append(result)

    aggregated: Dict[GroupKey, dict] = {}
    for key, rep_results in sorted(raw.items()):
        scenario, count, arch = key
        drones = [f'drone{i}' for i in range(count)]

        makespans = [r['makespan'] for r in rep_results]

        # Per-drone: gather each metric across reps
        dist_per_drone: Dict[str, List[float]] = {ns: [] for ns in drones}
        wps_per_drone:  Dict[str, List[int]]   = {ns: [] for ns in drones}

        for r in rep_results:
            for ns in drones:
                if ns in r['distances']:
                    dist_per_drone[ns].append(r['distances'][ns])
                if ns in r['waypoints']:
                    wps_per_drone[ns].append(r['waypoints'][ns])

        def _stats(vals):
            if not vals:
                return None, None
            return float(np.mean(vals)), float(np.std(vals, ddof=1) if len(vals) > 1 else 0.0)

        aggregated[key] = {
            'n_reps':          len(rep_results),
            'best_makespan':   float(min(makespans)),
            'mean_makespan':   float(np.mean(makespans)),
            'std_makespan':    float(np.std(makespans, ddof=1) if len(makespans) > 1 else 0.0),
            'per_drone': {
                ns: {
                    'dist_mean':  _stats(dist_per_drone[ns])[0],
                    'dist_std':   _stats(dist_per_drone[ns])[1],
                    'wps_mean':   _stats(wps_per_drone[ns])[0],
                    'wps_std':    _stats(wps_per_drone[ns])[1],
                    'n_dist_obs': len(dist_per_drone[ns]),
                    'n_wps_obs':  len(wps_per_drone[ns]),
                }
                for ns in drones
            },
        }

    return aggregated


# ---------------------------------------------------------------------------
# Output helpers
# ---------------------------------------------------------------------------

def _fmt(v, fmt='.2f'):
    return f'{v:{fmt}}' if v is not None else 'N/A'


def print_report(aggregated: Dict[GroupKey, dict]) -> None:
    print()
    for (scenario, count, arch), agg in aggregated.items():
        n = agg['n_reps']
        print(f'{"=" * 60}')
        print(f'  Scenario : {scenario}')
        print(f'  Count    : {count} drones   Arch: {arch}   Reps: {n}')
        print(f'{"=" * 60}')
        print(f'  Best makespan  : {_fmt(agg["best_makespan"])} s')
        print(f'  Mean makespan  : {_fmt(agg["mean_makespan"])} ± {_fmt(agg["std_makespan"])} s')
        print()
        print(f'  {"Drone":<8}  {"Distance (m)":<22}  {"Waypoints assigned":<22}')
        print(f'  {"-----":<8}  {"------------":<22}  {"------------------":<22}')
        for ns, stats in agg['per_drone'].items():
            dm, ds = stats['dist_mean'], stats['dist_std']
            wm, ws = stats['wps_mean'], stats['wps_std']
            dist_str = f'{_fmt(dm)} ± {_fmt(ds)}' if dm is not None else 'N/A'
            wps_str  = f'{_fmt(wm)} ± {_fmt(ws)}' if wm is not None else 'N/A'
            print(f'  {ns:<8}  {dist_str:<22}  {wps_str:<22}')
        print()


def write_csv(aggregated: Dict[GroupKey, dict], out_path: Path) -> None:
    rows = []
    for (scenario, count, arch), agg in aggregated.items():
        base = {
            'scenario':      scenario,
            'count':         count,
            'arch':          arch,
            'n_reps':        agg['n_reps'],
            'best_makespan': agg['best_makespan'],
            'mean_makespan': agg['mean_makespan'],
            'std_makespan':  agg['std_makespan'],
        }
        for ns, stats in agg['per_drone'].items():
            rows.append({
                **base,
                'drone':     ns,
                'dist_mean': stats['dist_mean'],
                'dist_std':  stats['dist_std'],
                'wps_mean':  stats['wps_mean'],
                'wps_std':   stats['wps_std'],
            })

    if not rows:
        print('[warn] no data to write', file=sys.stderr)
        return

    fieldnames = list(rows[0].keys())
    with out_path.open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)
    print(f'[metrics] CSV written to {out_path}')


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main() -> None:
    parser = argparse.ArgumentParser(
        description='Compute per-drone distance and waypoint metrics across all result runs.'
    )
    parser.add_argument(
        '--results-dir', type=Path, action='append', dest='results_dirs',
        metavar='DIR',
        help='Result directory to scan (may be repeated; default: results/)',
    )
    parser.add_argument(
        '--csv', type=Path, default=None,
        help='Write results to a CSV file at this path.',
    )
    args = parser.parse_args()

    roots = args.results_dirs or [RESULTS_ROOT]

    print('[metrics] loading evaluate_metrics ...')
    em = _load_em()

    print(f'[metrics] discovering runs in: {[str(r) for r in roots]}')
    runs = discover_runs(roots)
    if not runs:
        print('[metrics] no valid run directories found.', file=sys.stderr)
        sys.exit(1)
    print(f'[metrics] found {len(runs)} runs across '
          f'{len({(r["scenario"], r["count"], r["arch"]) for r in runs})} groups')

    print('[metrics] reading bags ...')
    aggregated = aggregate(runs, em)

    print_report(aggregated)

    if args.csv:
        write_csv(aggregated, args.csv)


if __name__ == '__main__':
    main()
