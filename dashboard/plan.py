#!/usr/bin/env python3
"""
plan.py -- read/update dashboard/plan.yaml (the paper-revision plan steps).

    python3 dashboard/plan.py                       # list steps
    python3 dashboard/plan.py set 2 in_progress --note "CBBA canonical WIP" --thread "Fix baselines"
    python3 dashboard/plan.py set 2 done
"""

import argparse
import sys
import time
from pathlib import Path

import yaml

PLAN = Path(__file__).parent / 'plan.yaml'
STATUSES = ('pending', 'in_progress', 'blocked', 'done')
HEADER = ''.join(l for l in PLAN.read_text().splitlines(keepends=True) if l.startswith('#'))


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    sub = p.add_subparsers(dest='cmd')
    s = sub.add_parser('set', help='update one step')
    s.add_argument('id', type=int)
    s.add_argument('status', choices=STATUSES)
    s.add_argument('--note')
    s.add_argument('--thread')
    args = p.parse_args()

    plan = yaml.safe_load(PLAN.read_text())
    if args.cmd == 'set':
        step = next((st for st in plan['steps'] if st['id'] == args.id), None)
        if step is None:
            sys.exit(f'no step with id {args.id}')
        step['status'] = args.status
        if args.note is not None:
            step['note'] = args.note
        if args.thread is not None:
            step['thread'] = args.thread
        step['updated'] = time.strftime('%Y-%m-%d %H:%M')
        PLAN.write_text(HEADER + yaml.safe_dump(plan, sort_keys=False, allow_unicode=True, width=200))
    for st in plan['steps']:
        print(f"{st['id']}. [{st['status']:<11}] {st['title']}"
              + (f"  — {st['note']}" if st.get('note') else ''))


if __name__ == '__main__':
    main()
