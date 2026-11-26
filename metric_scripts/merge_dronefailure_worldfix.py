#!/usr/bin/env python3
"""Merge world_dir-fixed DroneFailure_Runs reruns into results/run_drone_failure/,
replacing the runs affected by the world_file spawn-pose bug (see memory:
project_dronefailure_world_file_zero_assignment_bug).

Every completed run directory found under --rerun-dir (anything with a
metrics.txt) is moved into place; their old, buggy counterparts -- if
present -- are kept under a backup directory rather than deleted, in case
anything needs to be compared back. This makes the script reusable both for
the full 20-run worldfix sweep and for relaunching any subset of it (e.g. a
single config's reps that needs redoing).

Usage
-----
    python3 merge_dronefailure_worldfix.py
    python3 merge_dronefailure_worldfix.py --rerun-dir results/run_drone_failure_count5_decentralized_relaunch
"""
import argparse
import shutil
import sys
from pathlib import Path

SCRIPT_DIR = Path(__file__).parent
PROJECT_DIR = SCRIPT_DIR.parent
TARGET_DIR = PROJECT_DIR / 'results' / 'run_drone_failure'
BACKUP_DIR = PROJECT_DIR / 'results' / 'run_drone_failure_buggy_backup'


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--rerun-dir', type=Path,
                         default=PROJECT_DIR / 'results' / 'run_drone_failure_worldfix',
                         help='Directory passed as --results-dir to the worldfix rerun')
    args = parser.parse_args()

    names = sorted(d.name for d in args.rerun_dir.iterdir()
                    if d.is_dir() and (d / 'metrics.txt').exists())
    if not names:
        print(f'[merge] aborting: no completed run dirs (with metrics.txt) found '
              f'under {args.rerun_dir}', file=sys.stderr)
        sys.exit(1)

    incomplete = [d.name for d in args.rerun_dir.iterdir()
                  if d.is_dir() and not (d / 'metrics.txt').exists()]
    if incomplete:
        print(f'[merge] warning: {len(incomplete)} run dirs under {args.rerun_dir} have '
              f'no metrics.txt and will be skipped: {incomplete}', file=sys.stderr)

    print(f'[merge] found {len(names)} completed rerun dirs to merge: {names}')

    BACKUP_DIR.mkdir(parents=True, exist_ok=True)
    for n in names:
        old = TARGET_DIR / n
        new = args.rerun_dir / n
        if old.exists():
            backup_dest = BACKUP_DIR / n
            if backup_dest.exists():
                shutil.rmtree(backup_dest)
            shutil.move(str(old), str(backup_dest))
            print(f'[merge] backed up old {n} -> {backup_dest}')
        shutil.move(str(new), str(old))
        print(f'[merge] installed fixed {n}')

    print(f'\n[merge] done. {len(names)} runs replaced.')
    print(f'[merge] old buggy runs preserved under {BACKUP_DIR}')
    print('[merge] next: re-run `python3 CS_D7.5/analyze_collisions.py` to refresh '
          'collision_proximity[.csv|_aggregated.csv], then update D7.5.tex '
          '(see memory: project_dronefailure_world_file_zero_assignment_bug)')


if __name__ == '__main__':
    main()
