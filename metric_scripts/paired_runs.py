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

CACHE_VERSION = 2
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


# failure_injector.PANEL_BUSY_DIST: a drone this close to a panel is over it
PANEL_BUSY_DIST = 0.4
# as2_msgs/MissionUpdate actions
_EXECUTE, _PAUSE, _STOP = 0, 3, 5
# CS_D7.5/analyze_collisions.py: path-lock safety distance and physical radius
SAFETY_DISTANCE = 1.5
COLLISION_RADIUS = 0.5
AIRBORNE_Z = 1.0
SEP_DT = 0.1


def separation(records, t0: float) -> dict:
    """Minimum 3D distance between airborne drones on a common SEP_DT grid, and
    time spent below SAFETY_DISTANCE / COLLISION_RADIUS (one pair at a time is
    enough: the fleet-wide minimum is what is thresholded)."""
    import numpy as np
    tracks = []
    for r in records.values():
        if len(r.poses) < 2:
            continue
        a = np.asarray(r.poses)
        tracks.append(a)
    if len(tracks) < 2:
        return {'d_min': None, 't_below_safety': 0.0, 't_below_collision': 0.0}
    lo = max(min(a[0, 0] for a in tracks), t0)
    hi = max(a[-1, 0] for a in tracks)
    grid = np.arange(lo, hi, SEP_DT)
    pos = []
    for a in tracks:
        p = np.stack([np.interp(grid, a[:, 0], a[:, k]) for k in (1, 2, 3)], axis=1)
        alive = (grid >= a[0, 0]) & (grid <= a[-1, 0]) & (p[:, 2] > AIRBORNE_Z)
        p[~alive] = np.nan
        pos.append(p)
    dmin = np.full(len(grid), np.inf)
    for i in range(len(pos)):
        for j in range(i + 1, len(pos)):
            d = np.linalg.norm(pos[i] - pos[j], axis=1)
            dmin = np.fmin(dmin, np.where(np.isnan(d), np.inf, d))
    finite = np.isfinite(dmin)
    if not finite.any():
        return {'d_min': None, 't_below_safety': 0.0, 't_below_collision': 0.0}
    return {'d_min': float(dmin[finite].min()),
            't_d_min': float(grid[finite][dmin[finite].argmin()] - t0),
            't_below_safety': float((dmin < SAFETY_DISTANCE).sum() * SEP_DT),
            't_below_collision': float((dmin < COLLISION_RADIUS).sum() * SEP_DT)}


def reinspect_targets(bag_path: Path) -> list:
    """Panels actually re-inspected, in trigger order:
    [(t_abs, panel, [x, y], failed_winner)]; failed_winner names the re-auction
    winner when that drone had already failed (it can never fly the panel).

    The schedule's panel is not always the one flown: failure_injector.py swaps in
    the nearest inspected panel when it has not been inspected yet, and the hybrid
    applies the same rule in mission_executor.py. Decentralized methods leave the
    panel in the KB ('<wp> panelStatus anomaly' + its xCoord/yCoord facts); the
    hybrid publishes it on /panel_reinspection.
    """
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    from evaluate_metrics import _storage_id

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag_path), storage_id=_storage_id(bag_path)),
                rosbag2_py.ConverterOptions('', ''))
    type_map = {t.name: t.type for t in reader.get_all_topics_and_types()}
    topics = [t for t in type_map if t.endswith('/kb/add_fact') or t == '/panel_reinspection']
    if not topics:
        return []
    reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
    coords, anomalies, hybrid, winners, failed = {}, [], [], {}, set()
    while reader.has_next():
        topic, raw, ts_ns = reader.read_next()
        t = ts_ns * 1e-9
        msg = deserialize_message(raw, get_message(type_map[topic]))
        if topic == '/panel_reinspection':
            d = json.loads(msg.data)
            hybrid.append((t, None, [float(d['xyz'][0]), float(d['xyz'][1])]))
            continue
        for line in msg.data.split('\n'):
            p = line.split(maxsplit=2)
            if len(p) < 3:
                continue
            if p[1] in ('xCoord', 'yCoord'):
                coords.setdefault(p[0], {})[p[1]] = float(p[2].strip('"'))
            elif p[1] == 'panelStatus' and p[2].startswith('anomaly') \
                    and p[0] not in [a[1] for a in anomalies]:
                anomalies.append((t, p[0]))  # broadcast to every KB: keep the first
            elif p[1] == 'droneStatus' and p[2].startswith('failed'):
                failed.add(p[0])
            elif p[1] == 'assignedTo' and p[0] in [a[1] for a in anomalies] \
                    and p[0] not in winners:
                winners[p[0]] = (p[2], set(failed))  # re-auction winner, failed so far
    if hybrid:
        return [h + (None,) for h in hybrid]
    out = []
    for t, wp in anomalies:
        c = coords.get(wp, {})
        xy = [c['xCoord'], c['yCoord']] if 'xCoord' in c and 'yCoord' in c else None
        winner, failed_then = winners.get(wp, (None, set()))
        out.append((t, wp, xy, winner if winner in failed_then else None))
    return out


def reinspections(records, t0: float, reinspect: List[dict], anomaly_times: List[float],
                  targets: Optional[list] = None) -> list:
    """Per scheduled re-inspection (in progress order): anomaly time, the panel
    actually re-inspected, the first time a drone flies back over it, and the delay.

    A drone already over the panel when the anomaly fires has not re-inspected it:
    it must leave the panel (VISIT_THRESHOLD) and come back.
    """
    from evaluate_metrics import VISIT_THRESHOLD
    r2 = VISIT_THRESHOLD ** 2
    sched = sorted(reinspect, key=lambda e: e.get('at_progress', 0))
    targets = targets or []
    out = []
    for k, ev in enumerate(sched):
        xyz = ev.get('xyz')
        panel = ev.get('waypoint')
        if k < len(targets) and targets[k][2] is not None:
            t_an = round(targets[k][0] - t0, 2)
            xy = targets[k][2]
            panel = targets[k][1] or panel
        else:
            t_an = anomaly_times[k] if k < len(anomaly_times) else None
            xy = xyz[:2] if xyz is not None else None
        t_rev = None
        excluded = None
        if k < len(targets) and len(targets[k]) > 3 and targets[k][3]:
            excluded = f're-auctioned to failed drone {targets[k][3]}'
        if xy is not None and t_an is not None:
            for r in records.values():
                away = False
                for t, x, y, _z in r.poses:
                    if t - t0 <= t_an:
                        continue
                    near = (x - xy[0]) ** 2 + (y - xy[1]) ** 2 <= r2
                    if not near:
                        away = True
                    elif away:
                        t_rev = t - t0 if t_rev is None else min(t_rev, t - t0)
                        break
        if t_rev is None and excluded is None and xy is not None and t_an is not None:
            # a drone already over the panel when the anomaly fires and kept on it
            # (hybrid: cheapest insertion at its own position) never leaves it
            at = [min(rr.poses, key=lambda q: abs(q[0] - t0 - t_an)) for rr in records.values()
                  if rr.poses]
            # same radius as the simulation's busy-panel rule (failure_injector.py)
            if any((x - xy[0]) ** 2 + (y - xy[1]) ** 2 <= PANEL_BUSY_DIST ** 2
                   for _t, x, y, _z in at):
                excluded = 'drone already over the panel at the anomaly'
        out.append({'waypoint': panel, 'scheduled': ev.get('waypoint'), 'xy': xy,
                    'excluded': excluded,
                    't_anomaly': t_an, 't_revisit': t_rev,
                    'delay': (t_rev - t_an) if (t_rev is not None and t_an is not None
                                                and excluded is None) else None})
    return out


def bag_extract(run_dir: Path, drones: List[str], reinspect: Optional[List[dict]] = None) -> dict:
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
    # mission_executor.py (hybrid): STOP to a drone = its failure; PAUSE to the
    # whole fleet without a STOP = a panel re-inspection
    stops, pauses = [], []
    for ns, r in records.items():
        for t, action in r.mission_update_actions:
            if t0 is None:
                break
            if action == _STOP:
                stops.append((round(t - t0, 2), ns))
            elif action == _PAUSE:
                pauses.append((round(t - t0, 2), 'pause'))
    stops = _dedupe(stops)
    pause_t = [t for t, _ in _dedupe(pauses)
               if not any(abs(t - ts) <= 1.0 for ts, _ in stops)]
    kb_fail = [t for t, _ in _dedupe(failures)]
    kb_anom = [t for t, _ in _dedupe(anomalies)]
    fail_times = sorted(kb_fail + [t for t, _ in stops])
    anomaly_times = kb_anom or pause_t
    return {
        't_fail': fail_times[0] if fail_times else None,
        'fail_times': fail_times,
        'stops': [list(x) for x in stops],
        'reinspections': reinspections(records, t0, reinspect or [], anomaly_times,
                                       reinspect_targets(run_dir / 'bag') if reinspect else [])
        if t0 is not None else [],
        'separation': separation(records, t0) if t0 is not None else {},
        'steps': steps, 'n_wps': n_wps, 't0': t0,
        'kb_failures': kb_fail,
        'kb_anomalies': kb_anom,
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
            rec['bag'] = bag_extract(run_dir, _run_drones(run_dir, mission), rec['reinspect'])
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
