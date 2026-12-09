#!/usr/bin/env python3
"""audit_nominal_plans.py -- compare each method's initial (S0) plan with a min-max bound.

For each N, on the S1-S4 mission (FailRun_countN) and the world's start positions:
  * hybrid plan offline: MissionInterpreter.planner with and without Powell (what
    mission_executor.py --use-powell computes), per-drone waypoint count and route length
  * what each method actually flew in results/campaign_S0_nominal: waypoints assigned
    per drone, path length per drone, finish time per drone, makespan
  * OR-Tools min-max open VRP over the same waypoints and starts (oracle/minmax_vrp.py,
    the oracle's own solver): longest route = a lower bound on the longest route of any
    allocation of these waypoints

Run inside the container:  python3 metric_scripts/audit_nominal_plans.py [--time-limit 30]
"""
import argparse
import json
import math
import os
import subprocess
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / 'metric_scripts'))

from as2_interface.mission_manager import MissionInterpreter  # noqa: E402
from generate_failure_schedule import world_initial_positions  # noqa: E402
from utils.waypoint_progress import collect_waypoints  # noqa: E402

METHODS = ('centralized', 'decentralized', 'cbba')


def route_len(start, pts):
    total, cur = 0.0, start[:2]
    for p in pts:
        total += math.dist(cur, p[:2])
        cur = p[:2]
    return total


def hybrid_plan(spec, starts, powell):
    _, mission = MissionInterpreter.planner(0, spec, True, starts, None, False, use_powell=powell)
    out = {}
    for d in starts:
        pts = [list(map(float, wp[:3])) for wp in collect_waypoints({d: mission[d]})] \
            if isinstance(mission, dict) and d in mission else []
        out[d] = pts
    return out


def flown(run_dir, drones):
    from evaluate_metrics import read_bag, path_length
    recs = read_bag(run_dir / 'bag', drones)
    t0 = min(r.poses[0][0] for r in recs.values() if r.poses)
    return {d: {'n_wps': len(r.wp_assigned), 'path_m': round(path_length(r.poses), 1),
                'end_s': round(r.poses[-1][0] - t0, 1)} for d, r in recs.items()}


def ortools(starts, points, limit):
    env = {**os.environ, 'PYTHONPATH': os.environ.get('ORACLE_PYTHONPATH', '/root/venvs/oracle')}
    req = json.dumps({'starts': {d: p[:2] for d, p in starts.items()},
                      'points': {f'wp_{i}': p[:2] for i, p in enumerate(points)},
                      'time_limit': limit})
    out = subprocess.run(['python3', str(ROOT / 'oracle' / 'minmax_vrp.py')], input=req,
                         capture_output=True, text=True, env=env, timeout=limit + 120)
    res = json.loads(out.stdout)
    pts = {f'wp_{i}': p for i, p in enumerate(points)}
    lens = {d: round(route_len(starts[d], [pts[w] for w in r]), 1) for d, r in res['routes'].items()}
    return {'status': res['status'], 'max_route_m': round(res['max_route_m'], 1),
            'per_drone_m': lens, 'n_wps': {d: len(r) for d, r in res['routes'].items()}}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--time-limit', type=float, default=30.0)
    ap.add_argument('--out', type=Path, default=ROOT / 'results' / 'paired_analysis_v2_common' / 'nominal_plan_audit.json')
    args = ap.parse_args()
    report = {}
    for n in (2, 3, 4, 5):
        spec = yaml.safe_load((ROOT / f'missions/FailRun/FailRun_count{n}.yaml').read_text())
        starts = world_initial_positions(ROOT / f'config/exp_config/FailRun/FailRun_count{n}.yaml')
        _, mission = MissionInterpreter.planner(0, spec, True, starts, None, False)
        points = collect_waypoints(mission)
        row = {'n_wps': len(points), 'starts': starts}
        for powell in (False, True):
            plan = hybrid_plan(spec, starts, powell)
            row[f'hybrid_plan_powell={powell}'] = {
                d: {'n_wps': len(p), 'route_m': round(route_len(starts[d], p), 1)} for d, p in plan.items()}
        for m in METHODS:
            rd = ROOT / f'results/campaign_S0_nominal/S0_nominal_FailRun_count{n}_{m}'
            ms = yaml.safe_load((rd / 'metrics.yaml').read_text())
            row[f'S0_{m}'] = {'makespan_s': round(ms['makespan'], 1),
                              'path_total_m': round(ms['path_total'], 1),
                              'per_drone': flown(rd, list(starts))}
        row['ortools'] = ortools(starts, points, args.time_limit)
        report[n] = row
        print(json.dumps({n: row}, indent=1), flush=True)
    args.out.write_text(json.dumps(report, indent=1))


if __name__ == '__main__':
    main()
