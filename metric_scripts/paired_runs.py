#!/usr/bin/env python3
"""paired_runs.py -- discover and extract the runs of the paired campaigns.

A run is a directory results/<campaign>/<run>/ written by run_experiments.py
with events.yaml (mode, rep, mission, scheduled events), metrics.yaml,
comm.yaml and bag/.  For each run this module builds one flat record:

  identity     campaign, run, mission, scenario (S0-S4), n, method, rep
  schedule     the failure / reinspect events the run was given (for pairing)
  status       campaign-JSON state/error/attempt, which files exist
  scalars      everything in metrics.yaml (comm totals included)
  bag-derived  utilization step curve, t0, KB event times (drone failures,
               panel anomalies, oracle solve times)

The bag pass is the only slow step, so each record is cached as JSON in
results/_paired_cache/<campaign>/<run>.json and rebuilt only when the run's
metrics.yaml / events.yaml / bag change.  Re-running after the campaign has
progressed therefore only reads the new bags.

Runs inside the container (needs rosbag2_py for the bag pass):
    python3 metric_scripts/paired_runs.py results/campaign_S3 [-v]
"""

__authors__ = 'Guillermo GP-Lenza'
__license__ = 'BSD-3-Clause'

import argparse
import json
import re
import sys
from pathlib import Path
from typing import Dict, Iterable, List, Optional

import yaml

SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_DIR = SCRIPT_DIR.parent
sys.path.insert(0, str(SCRIPT_DIR))

CACHE_VERSION = 1
CACHE_ROOT = PROJECT_DIR / 'results' / '_paired_cache'

# mission stem prefix -> scenario label used in the paper
SCENARIOS = {
    'No_Fail_Run': 'S0',
    'FailRun': 'S1',
    'multi_drone_failure': 'S2',
    'multi_panel_failure_runs': 'S3',
    'multi_panel_drone_failure': 'S4',
}

_MISSION_RE = re.compile(r'^(?P<base>.+)_count(?P<n>\d+)$')


def parse_mission(stem: str) -> tuple:
    """'multi_panel_failure_runs_count3' -> ('S3', 3, 'multi_panel_failure_runs')."""
    m = _MISSION_RE.match(stem)
    if not m:
        return None, None, stem
    base = m.group('base')
    return SCENARIOS.get(base, base), int(m.group('n')), base


# ---------------------------------------------------------------------------
# Campaign JSON (run state written by run_experiments.py)
# ---------------------------------------------------------------------------

def campaign_states(campaign_dir: Path) -> Dict[str, dict]:
    """run name -> its latest entry over every _campaigns/*.json (relaunches win)."""
    states: Dict[str, dict] = {}
    for f in sorted((campaign_dir / '_campaigns').glob('*.json')):
        try:
            doc = json.loads(f.read_text())
        except (OSError, json.JSONDecodeError):
            continue
        for r in doc.get('runs', []):
            prev = states.get(r['name'])
            if prev is None or (r.get('started') or 0) >= (prev.get('started') or 0):
                states[r['name']] = dict(r, campaign_file=f.name,
                                         campaign_status=doc.get('status'))
    return states


# ---------------------------------------------------------------------------
# Bag pass
# ---------------------------------------------------------------------------

def _run_drones(run_dir: Path, mission_stem: str) -> List[str]:
    for spec_file in run_dir.glob('tmp*.yaml'):
        try:
            return [str(u) for u in yaml.safe_load(spec_file.read_text())['uavList']]
        except Exception:
            pass
    mission = next(iter((PROJECT_DIR / 'missions').rglob(f'{mission_stem}.yaml')), None)
    if mission is not None:
        return [str(u) for u in yaml.safe_load(mission.read_text())['uavList']]
    raise FileNotFoundError(f'no uavList for {run_dir.name}')


def _dedupe(events: List[tuple], window_s: float = 1.0) -> List[tuple]:
    """KB facts are broadcast to every drone's KB: keep one per (key, ~time)."""
    out: List[tuple] = []
    for ev in sorted(events):
        if not any(o[1:] == ev[1:] and abs(o[0] - ev[0]) <= window_s for o in out):
            out.append(ev)
    return out


def bag_extract(run_dir: Path, drones: List[str]) -> dict:
    from evaluate_metrics import read_bag
    from plot_utilization import utilization_over_time

    records = read_bag(run_dir / 'bag', drones)
    steps, n_wps = utilization_over_time(records)
    starts = [r.poses[0][0] for r in records.values() if r.poses]
    t0 = min(starts) if starts else None

    failures, anomalies, solves = [], [], []
    for ns, r in records.items():
        for t, pred, obj in r.kb_events:
            if t0 is None:
                break
            obj0 = obj.split('\n')[0].split()
            if pred == 'droneStatus' and obj0[:1] == ['failed']:
                # subject is not kept by read_bag; the failed drone is the
                # one that stops reporting poses first, resolved below
                failures.append((round(t - t0, 2), 'failed'))
            elif pred == 'panelStatus' and obj0[:1] == ['anomaly']:
                anomalies.append((round(t - t0, 2), 'anomaly'))
            elif pred == 'solveTime' and obj0:
                try:
                    solves.append((round(t - t0, 2), float(obj0[0].strip('"'))))
                except ValueError:
                    pass
    last_pose = {ns: round(r.poses[-1][0] - t0, 2) for ns, r in records.items()
                 if r.poses and t0 is not None}
    return {
        'steps': steps, 'n_wps': n_wps, 't0': t0,
        'kb_failures': [t for t, _ in _dedupe(failures)],
        'kb_anomalies': [t for t, _ in _dedupe(anomalies)],
        'oracle_solves': [list(s) for s in _dedupe(solves, window_s=0.5)],
        'last_pose_s': last_pose,
        'n_poses': {ns: len(r.poses) for ns, r in records.items()},
    }


# ---------------------------------------------------------------------------
# One run -> record (cached)
# ---------------------------------------------------------------------------

def _stamp(run_dir: Path) -> dict:
    def mtime(p: Path) -> Optional[float]:
        return p.stat().st_mtime if p.exists() else None
    bag = run_dir / 'bag'
    return {'events': mtime(run_dir / 'events.yaml'),
            'metrics': mtime(run_dir / 'metrics.yaml'),
            'comm': mtime(run_dir / 'comm.yaml'),
            'bag': max((mtime(p) or 0 for p in bag.glob('*')), default=None)
            if bag.is_dir() else None}


def _read_yaml(path: Path) -> Optional[dict]:
    try:
        return yaml.safe_load(path.read_text()) if path.exists() else None
    except (OSError, yaml.YAMLError):
        return None


def build_record(run_dir: Path, state: Optional[dict], with_bag: bool = True) -> dict:
    ev = _read_yaml(run_dir / 'events.yaml') or {}
    mission = ev.get('mission') or (state or {}).get('mission_file', '').rsplit('/', 1)[-1][:-5]
    scenario, n, base = parse_mission(mission)
    metrics = _read_yaml(run_dir / 'metrics.yaml')
    comm = _read_yaml(run_dir / 'comm.yaml')
    rec = {
        'cache_version': CACHE_VERSION,
        'campaign': run_dir.parent.name,
        'run': run_dir.name,
        'mission': mission, 'mission_base': base,
        'scenario': scenario, 'n': n,
        'method': ev.get('mode') or (state or {}).get('method'),
        'rep': ev.get('rep') or (state or {}).get('rep'),
        'failure': ev.get('failure') or [],
        'reinspect': ev.get('reinspect') or [],
        'state': (state or {}).get('state'),
        'error': (state or {}).get('error'),
        'attempt': (state or {}).get('attempt'),
        'files': {k: (run_dir / f).exists() for k, f in
                  [('events', 'events.yaml'), ('metrics', 'metrics.yaml'),
                   ('comm', 'comm.yaml'), ('bag', 'bag/metadata.yaml')]},
        'metrics': metrics or {},
        'comm_per_drone': (comm or {}).get('per_drone', {}),
        'stamp': _stamp(run_dir),
        'bag': None, 'bag_error': None,
    }
    if with_bag and metrics and rec['files']['bag']:
        try:
            rec['bag'] = bag_extract(run_dir, _run_drones(run_dir, mission))
        except Exception as e:  # a broken bag is a data-quality finding, not a crash
            rec['bag_error'] = f'{type(e).__name__}: {e}'
    return rec


def _cache_path(run_dir: Path) -> Path:
    return CACHE_ROOT / run_dir.parent.name / f'{run_dir.name}.json'


def load_record(run_dir: Path, state: Optional[dict], with_bag: bool = True,
                refresh: bool = False) -> dict:
    cp = _cache_path(run_dir)
    if cp.exists() and not refresh:
        try:
            cached = json.loads(cp.read_text())
            if (cached.get('cache_version') == CACHE_VERSION
                    and cached.get('stamp') == _stamp(run_dir)
                    and (cached.get('bag') is not None or not with_bag
                         or not cached['files'].get('metrics'))):
                # state may move on (queued -> done) without the files changing
                cached['state'] = (state or {}).get('state', cached.get('state'))
                cached['error'] = (state or {}).get('error', cached.get('error'))
                return cached
        except (OSError, json.JSONDecodeError, KeyError):
            pass
    rec = build_record(run_dir, state, with_bag=with_bag)
    # only cache finished runs: a run still being written would be stale
    if rec['files']['metrics']:
        cp.parent.mkdir(parents=True, exist_ok=True)
        cp.write_text(json.dumps(rec))
    return rec


def iter_run_dirs(campaign_dir: Path) -> Iterable[Path]:
    for d in sorted(campaign_dir.iterdir()):
        if d.is_dir() and not d.name.startswith('_') and (d / 'events.yaml').exists():
            yield d


def collect(campaign_dirs: List[Path], with_bag: bool = True, refresh: bool = False,
            verbose: bool = False) -> List[dict]:
    """Records for every run dir in the campaigns, plus campaign-JSON runs that
    never produced a directory (state only, so the quality report sees them)."""
    out: List[dict] = []
    for cdir in campaign_dirs:
        states = campaign_states(cdir)
        seen = set()
        for rd in iter_run_dirs(cdir):
            seen.add(rd.name)
            rec = load_record(rd, states.get(rd.name), with_bag=with_bag, refresh=refresh)
            if verbose:
                print(f'  {rd.name}: {"bag ok" if rec["bag"] else rec["bag_error"] or "no bag pass"}',
                      file=sys.stderr)
            out.append(rec)
        for name, st in states.items():
            if name in seen:
                continue
            stem = st.get('mission_file', '').rsplit('/', 1)[-1][:-5]
            scenario, n, base = parse_mission(stem)
            out.append({'campaign': cdir.name, 'run': name, 'mission': stem,
                        'mission_base': base, 'scenario': scenario, 'n': n,
                        'method': st.get('method'), 'rep': st.get('rep'),
                        'failure': st.get('failure') or [], 'reinspect': st.get('reinspect') or [],
                        'state': st.get('state'), 'error': st.get('error'),
                        'attempt': st.get('attempt'), 'files': {}, 'metrics': {},
                        'comm_per_drone': {}, 'bag': None, 'bag_error': None})
    return out


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('campaigns', nargs='+', type=Path)
    ap.add_argument('--refresh', action='store_true', help='ignore the cache')
    ap.add_argument('--no-bag', action='store_true', help='skip the bag pass')
    ap.add_argument('-v', '--verbose', action='store_true')
    args = ap.parse_args()
    recs = collect(args.campaigns, with_bag=not args.no_bag, refresh=args.refresh,
                   verbose=args.verbose)
    done = sum(1 for r in recs if r['files'].get('metrics'))
    print(f'{len(recs)} runs, {done} with metrics, '
          f'{sum(1 for r in recs if r.get("bag"))} with bag curves')


if __name__ == '__main__':
    main()
