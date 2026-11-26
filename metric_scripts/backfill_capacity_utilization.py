#!/usr/bin/env python3
"""Recompute capacity_utilization for existing drone-failure rosbags after the
timestamp-gated dedup fix in evaluate_metrics.py, rewriting metrics.yaml/
metrics.txt in place. No bag re-recording needed -- pure post-processing fix.
"""
import io
import sys
import yaml
import contextlib
from pathlib import Path

from evaluate_metrics import read_bag, print_report, capacity_utilization

RESULTS_ROOT = Path(__file__).parent.parent / 'results' / 'unused' / 'run_drone_failure'
FAILED_DRONE = 'drone1'


def drone_list(run_dir: Path) -> list:
    spec_files = list(run_dir.glob('tmp*.yaml'))
    spec = yaml.safe_load(spec_files[0].read_text())
    return spec['uavList']


def backfill(run_dir: Path) -> None:
    bag_path = run_dir / 'bag'
    drones = drone_list(run_dir)

    records = read_bag(bag_path, drones)

    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        print_report(records, failed_drone=FAILED_DRONE)
    (run_dir / 'metrics.txt').write_text(buf.getvalue().lstrip('\n') + '\n')

    metrics_yaml = run_dir / 'metrics.yaml'
    data = yaml.safe_load(metrics_yaml.read_text())
    old = data.get('utilization')
    new = capacity_utilization(records, failed_drone=FAILED_DRONE)
    data['utilization'] = new
    metrics_yaml.write_text(yaml.safe_dump(data, sort_keys=False))

    print(f'{run_dir.name}: utilization {old:.4f} -> {new:.4f}')


def main() -> None:
    run_dirs = sorted(d for d in RESULTS_ROOT.iterdir() if d.is_dir())
    print(f'[backfill] {len(run_dirs)} drone-failure runs found')
    for run_dir in run_dirs:
        backfill(run_dir)


if __name__ == '__main__':
    main()
