#!/usr/bin/env python3
"""Coverage-planner mission sender with optional live failure injection.

Combines send_mission.py (auction-based task allocation) with failure_injector.py
(KB-based drone failure injection) in a single command.

Failure injection is launched as a background subprocess that shares the current
process's ROS2 environment — no tmux required.

Usage:
    # No failures (identical to send_mission.py):
    python3 send_mission_real.py missions/FailRun/FailRun_count3.yaml

    # Inject one failure at 35% progress:
    python3 send_mission_real.py missions/FailRun/FailRun_count3.yaml \\
        --failure drone1,0.35

    # Two failures — drone1 at 35%, drone2 at 60% (20s min delay each):
    python3 send_mission_real.py missions/FailRun/FailRun_count3.yaml \\
        --failure drone1,0.35 \\
        --failure drone2,0.60,30

Each --failure value is: drone,at_progress[,delay[,max_delay]]
  drone        — namespace of the drone to fail (e.g. drone1)
  at_progress  — fleet completion fraction [0, 1] at which to inject (e.g. 0.35)
  delay        — min wall-clock seconds since mission start before injection (default 20)
  max_delay    — hard-override seconds; inject regardless of progress (default 300)
"""

__authors__ = 'Guillermo GP-Lenza'
__copyright__ = 'Copyright (c) 2024 Universidad Politécnica de Madrid'
__license__ = 'BSD-3-Clause'

import argparse
import json
import os
import subprocess
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import yaml

import rclpy

from send_mission import (
    read_initial_positions,
    plan_waypoints,
    extract_panel_params,
    build_auction_mission,
    MissionSender,
)

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))


# ── failure spec parsing ──────────────────────────────────────────────────────

def parse_failure(spec: str) -> dict:
    """Parse 'drone,at_progress[,delay[,max_delay]]' into a failure dict."""
    parts = [p.strip() for p in spec.split(',')]
    if len(parts) < 2:
        raise argparse.ArgumentTypeError(
            f'--failure needs at least drone,at_progress — got: {spec!r}')
    entry = {
        'drone':       parts[0],
        'at_progress': float(parts[1]),
        'delay':       float(parts[2]) if len(parts) > 2 else 20.0,
        'max_delay':   float(parts[3]) if len(parts) > 3 else 300.0,
    }
    if not (0.0 <= entry['at_progress'] <= 1.0):
        raise argparse.ArgumentTypeError(
            f'at_progress must be in [0, 1], got {entry["at_progress"]}')
    return entry


# ── failure injector subprocess ───────────────────────────────────────────────

def start_failure_injector(failures: list, drones: list,
                            mission_file: str) -> tuple[subprocess.Popen, str]:
    """Write a temp JSON config and launch failure_injector.py as a subprocess.

    Returns (process, config_path) so the caller can wait/kill and clean up.
    The subprocess inherits the current environment (ROS2 already sourced).
    """
    cfg = {
        'failures':     failures,
        'drones':       drones,
        'mission_file': mission_file,
    }
    tmp = tempfile.NamedTemporaryFile(
        mode='w', suffix='_fi_config.json', delete=False, dir='/tmp')
    json.dump(cfg, tmp)
    tmp.flush()
    tmp.close()

    injector = os.path.join(SCRIPT_DIR, 'failure_injector.py')
    proc = subprocess.Popen(
        [sys.executable, injector, tmp.name],
        cwd=SCRIPT_DIR,
    )
    print(f'[failure] injector started (pid {proc.pid})  config: {tmp.name}', flush=True)
    return proc, tmp.name


def stop_failure_injector(proc: subprocess.Popen, config_path: str) -> None:
    if proc.poll() is None:
        proc.terminate()
        try:
            proc.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            proc.kill()
    try:
        os.unlink(config_path)
    except FileNotFoundError:
        pass
    print('[failure] injector stopped', flush=True)


# ── main ──────────────────────────────────────────────────────────────────────

def main() -> int:
    parser = argparse.ArgumentParser(
        description='Coverage-planner mission sender with optional live failure injection.',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
FAILURE INJECTION
-----------------
Use --failure (repeatable) to inject one or more drone failures mid-mission.
Each value is a comma-separated string with up to four fields:

  DRONE         Drone namespace to fail, e.g. drone1
  AT_PROGRESS   Fleet completion fraction [0.0–1.0] at which to inject.
                  0.35 means "after 35%% of all waypoints are finished".
  DELAY         (optional) Minimum wall-clock seconds since mission start
                  before the injection fires. Default: 20
  MAX_DELAY     (optional) Hard-override: inject at this many seconds
                  regardless of AT_PROGRESS. Default: 300

Failures are injected in order of AT_PROGRESS.  Each one waits for the
previous drone's recovery (all surviving drones receive EXECUTE with a
higher mission_id) before the next failure fires.

Examples
--------
  # Fail drone1 at 35%% progress (20 s min delay):
  python3 send_mission_real.py missions/FailRun/FailRun_count3.yaml \\
      --failure drone1,0.35

  # Fail drone2 at 60%% with a 30 s min delay:
  python3 send_mission_real.py missions/FailRun/FailRun_count3.yaml \\
      --failure drone2,0.60,30

  # Two sequential failures (drone1 first, then drone2 after recovery):
  python3 send_mission_real.py missions/FailRun/FailRun_count3.yaml \\
      --failure drone1,0.35 \\
      --failure drone2,0.60,30,600
""")
    parser.add_argument('mission', help='Path to the YAML mission file')
    parser.add_argument('-s', '--use-sim-time', action='store_true', default=False,
                        help='Use simulation time (pass to drone interfaces)')
    parser.add_argument('-v', '--verbose', action='store_true', default=False,
                        help='Verbose drone interface output')
    parser.add_argument('--no-panels', action='store_true',
                        help='Skip publishing solar panel markers to the AR overlay')
    parser.add_argument(
        '--failure', metavar='DRONE,AT_PROGRESS[,DELAY[,MAX_DELAY]]',
        action='append', dest='failures', default=[],
        help=(
            'Inject a drone failure mid-mission. '
            'Format: DRONE,AT_PROGRESS[,DELAY[,MAX_DELAY]]. '
            'Repeat for multiple failures. '
            'See epilog for full details.'
        ))
    args = parser.parse_args()

    failures = [parse_failure(f) for f in args.failures]

    with open(args.mission, 'r', encoding='utf-8') as fh:
        payload = yaml.safe_load(fh)

    takeoff_height = float(payload.get('takeoff_height', 2.0))
    uav_names = [str(u) for u in payload['uavList']]

    # Validate failure drone names against the mission's uavList
    for f in failures:
        if f['drone'] not in uav_names:
            print(
                f'[failure] WARNING: {f["drone"]!r} is not in the mission uavList '
                f'{uav_names} — injection may have no effect')

    rclpy.init()

    print('[send_mission] reading initial drone positions...')
    initial_positions = read_initial_positions(uav_names, args.use_sim_time, args.verbose)
    print(f'[send_mission] positions: {initial_positions}')

    print('[send_mission] running coverage planner...')
    waypoints = plan_waypoints(payload, initial_positions)
    print(f'[plan] {len(waypoints)} unique coverage waypoints for {len(uav_names)} drones')

    panel_orientation, arena_size_x, arena_size_y = extract_panel_params(payload)

    plans = build_auction_mission(uav_names, takeoff_height, waypoints)

    # Launch failure injector before sending the mission so it is subscribed and
    # ready before any KB facts are published.
    fi_proc, fi_config = None, None
    if failures:
        mission_path = os.path.abspath(args.mission)
        for f in failures:
            print(
                f'[failure] will inject {f["drone"]} at {f["at_progress"]:.0%} progress  '
                f'(min_delay={f["delay"]:.0f}s  max_delay={f["max_delay"]:.0f}s)')
        fi_proc, fi_config = start_failure_injector(failures, uav_names, mission_path)

    node = MissionSender(
        plans, waypoints, drone_names=uav_names, mission_id=0,
        use_sim_time=args.use_sim_time, no_panels=args.no_panels,
        panel_orientation=panel_orientation,
        arena_size_x=arena_size_x, arena_size_y=arena_size_y)
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()
        if fi_proc is not None:
            stop_failure_injector(fi_proc, fi_config)

    print('Mission complete')
    return 0


if __name__ == '__main__':
    sys.exit(main())
