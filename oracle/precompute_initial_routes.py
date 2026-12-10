#!/usr/bin/env python3
"""precompute_initial_routes.py -- oracle (OR-Tools min-max open VRP) initial plan of a mission.

The S0 oracle runs start from the oracle's own allocation instead of the auction's.
The solver is deterministic for a given input, so the plan is computed once, before
the run (send_mission.py --initial-routes), and its solve time never enters the makespan.
Waypoint names and order are those send_mission.py gives (wp_<index>), from the
world's start positions.

    python3 oracle/precompute_initial_routes.py missions/FailRun/FailRun_count{2,3,4,5}.yaml \
        --world-dir config/exp_config/FailRun --out-dir experiments/paired/oracle_s0_routes
"""
import argparse
import json
import os
import subprocess
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from generate_failure_schedule import mission_waypoints, world_initial_positions  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('missions', nargs='+', type=Path)
    ap.add_argument('--world-dir', type=Path, required=True)
    ap.add_argument('--out-dir', type=Path, required=True)
    ap.add_argument('--time-limit', type=float, default=30.0)
    args = ap.parse_args()
    args.out_dir.mkdir(parents=True, exist_ok=True)
    env = {**os.environ, 'PYTHONPATH': os.environ.get('ORACLE_PYTHONPATH', '/root/venvs/oracle')}
    for mf in args.missions:
        spec = yaml.safe_load(mf.read_text())
        starts = world_initial_positions(args.world_dir / mf.name)
        wps = mission_waypoints(spec, starts)
        points = {f'wp_{i}': [float(w[0]), float(w[1])] for i, w in enumerate(wps)}
        req = {'starts': {d: p[:2] for d, p in starts.items()}, 'points': points,
               'time_limit': args.time_limit}
        out = subprocess.run(['python3', str(ROOT / 'oracle' / 'minmax_vrp.py')],
                             input=json.dumps(req), capture_output=True, text=True, env=env,
                             timeout=args.time_limit + 120)
        res = json.loads(out.stdout)
        res.update(points=points, starts=req['starts'], mission=mf.stem,
                   height=float(wps[0][2]) if wps else None)
        (args.out_dir / f'{mf.stem}.json').write_text(json.dumps(res, indent=1))
        print(mf.stem, res['status'], f"max_route={res['max_route_m']:.1f} m",
              {d: len(r) for d, r in res['routes'].items()})


if __name__ == '__main__':
    main()
