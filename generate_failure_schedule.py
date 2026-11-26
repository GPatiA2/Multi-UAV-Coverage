#!/usr/bin/env python3
"""generate_failure_schedule.py -- seeded failure schedule shared by every method.

Produces one YAML file that fixes, for every (scenario, drone count, repetition),
which drones fail, at which fleet progress, and which panel turns anomalous.
run_experiments.py reads it (entry key `failure_schedule:`) and overrides each
run's `failure` / `reinspect` with the scheduled entries, so all methods see the
same events in the same repetition (paired design).

All injections are progress-based: `at_progress` is the fraction of the original
coverage waypoints already inspected, so the event falls in the same mission
phase regardless of each method's makespan.

Each (mission, rep) cell has its own RNG seeded from hash(seed, mission, rep), so
adding a scenario or more reps never changes the cells that already exist.

Output layout
-------------
    seed: 20261126
    reps: 10
    progress_range: [0.2, 0.6]
    runs:
      FailRun_count3:            # mission file stem
        - rep: 1
          failure:   [{drone: drone2, at_progress: 0.431}]
          reinspect: []
        - rep: 2
          ...
      multi_panel_failure_runs_count3:
        - rep: 1
          failure: []
          reinspect: [{at_progress: 0.27, waypoint: wp_14, xyz: [x, y, z]}, ...]

Usage
-----
    python3 generate_failure_schedule.py                       # defaults below
    python3 generate_failure_schedule.py --seed 7 --reps 10 -o experiments/failure_schedule.yaml
"""

__authors__ = 'Guillermo GP-Lenza'
__license__ = 'BSD-3-Clause'

import argparse
import hashlib
import random
import sys
from pathlib import Path

import yaml

SCRIPT_DIR = Path(__file__).parent
sys.path.insert(0, str(SCRIPT_DIR))

# scenario label -> (mission dir, drone failures per run, panel anomalies per run)
SCENARIOS = {
    'S1': ('missions/FailRun',                   1, 0),
    'S2': ('missions/multi_drone_failure',       2, 0),
    'S3': ('missions/multi_panel_failure_runs',  0, 2),
    'S4': ('missions/multi_panel_drone_failure', 1, 1),
}

DEFAULT_SEED = 20261126
DEFAULT_REPS = 10
PROGRESS_RANGE = (0.2, 0.6)
# Minimum progress gap between two events of the same kind in one run. Must be
# >= failure_injector._MIN_PROGRESS_GAP so the injector never has to delay one.
MIN_GAP = 0.10


def _cell_rng(seed: int, stem: str, rep: int) -> random.Random:
    digest = hashlib.sha256(f'{seed}:{stem}:{rep}'.encode()).hexdigest()
    return random.Random(int(digest[:16], 16))


def _draw_progress(rng: random.Random, k: int) -> list:
    """k sorted progress values in PROGRESS_RANGE, pairwise >= MIN_GAP apart."""
    lo, hi = PROGRESS_RANGE
    while True:
        vals = sorted(round(rng.uniform(lo, hi), 3) for _ in range(k))
        if all(b - a >= MIN_GAP for a, b in zip(vals, vals[1:])):
            return vals


def world_initial_positions(world_file: Path) -> dict:
    """{drone: [x, y, z]} from a world config's vehicle_initial_pose entries."""
    world = yaml.safe_load(Path(world_file).read_text())
    return {
        name: [float(cfg['platform']['ros__parameters']['vehicle_initial_pose'][c])
               for c in 'xyz']
        for name, cfg in world.items()
        if isinstance(cfg, dict) and 'platform' in cfg
        and 'vehicle_initial_pose' in cfg['platform'].get('ros__parameters', {})
    }


def mission_waypoints(spec: dict, initial_positions: dict) -> list:
    """Coverage waypoints in the order send_mission.py names them (wp_<index>).

    The sweep order depends on the drones' start positions, so this must use
    the same positions the simulator spawns them at (the world file).
    """
    from as2_interface.mission_manager import MissionInterpreter
    from utils.waypoint_progress import collect_waypoints
    max_wp_distance = spec.get('max_wp_distance')
    _, mission = MissionInterpreter.planner(
        0, spec, bool(spec.get('use_cartesian_coordinates', False)), initial_positions,
        float(max_wp_distance) if max_wp_distance is not None else None,
        bool(spec.get('filter_collinear', False)))
    return collect_waypoints(mission)


def build_cell(seed: int, stem: str, rep: int, drones: list, waypoints: list,
               n_fail: int, n_panel: int) -> dict:
    rng = _cell_rng(seed, stem, rep)
    failure = []
    if n_fail:
        victims = rng.sample(drones, n_fail)
        for drone, prog in zip(victims, _draw_progress(rng, n_fail)):
            failure.append({'drone': drone, 'at_progress': prog})
    reinspect = []
    if n_panel:
        for prog in _draw_progress(rng, n_panel):
            idx = rng.randrange(len(waypoints))
            reinspect.append({
                'at_progress': prog,
                'waypoint': f'wp_{idx}',
                'xyz': [round(float(c), 3) for c in waypoints[idx]],
            })
    return {'rep': rep, 'failure': failure, 'reinspect': reinspect}


def generate(seed: int, reps: int, scenarios: list) -> dict:
    runs = {}
    for label in scenarios:
        mission_dir, n_fail, n_panel = SCENARIOS[label]
        for mf in sorted((SCRIPT_DIR / mission_dir).glob('*.yaml')):
            spec = yaml.safe_load(mf.read_text())
            drones = [str(u) for u in spec['uavList']]
            waypoints = []
            if n_panel:
                world_file = (SCRIPT_DIR / 'config' / 'exp_config'
                              / Path(mission_dir).name / mf.name)
                waypoints = mission_waypoints(spec, world_initial_positions(world_file))
            runs[mf.stem] = [
                build_cell(seed, mf.stem, r, drones, waypoints, n_fail, n_panel)
                for r in range(1, reps + 1)
            ]
            print(f'  {label} {mf.stem}: {len(drones)} drones, '
                  f'{len(waypoints) or "-"} wps, {reps} reps')
    return {
        'seed': seed,
        'reps': reps,
        'progress_range': list(PROGRESS_RANGE),
        'min_gap': MIN_GAP,
        'runs': runs,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description='Seeded failure schedule generator')
    parser.add_argument('--seed', type=int, default=DEFAULT_SEED)
    parser.add_argument('--reps', type=int, default=DEFAULT_REPS)
    parser.add_argument('--scenarios', nargs='+', default=list(SCENARIOS),
                        choices=list(SCENARIOS))
    parser.add_argument('-o', '--output', type=Path,
                        default=SCRIPT_DIR / 'experiments' / 'failure_schedule.yaml')
    args = parser.parse_args()

    schedule = generate(args.seed, args.reps, args.scenarios)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(yaml.dump(schedule, default_flow_style=None, sort_keys=False))
    n = sum(len(v) for v in schedule['runs'].values())
    print(f'[schedule] {n} cells written to {args.output}')


if __name__ == '__main__':
    main()
