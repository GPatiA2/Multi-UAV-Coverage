#!/usr/bin/env python3
"""oracle_freeze.py -- how long each oracle re-plan holds the fleet, from the bags.

The oracle is a reference for plan quality, so its time is discounted entirely, not
only the OR-Tools solve: for each logged solve (KB `oracle solveTime`, time t_s) the
re-plan freezes the fleet from the oracle's PAUSE to the survivors (the first PAUSE in
[t_s - WINDOW, t_s]; if there is none, because the oracle stalled for longer before solving,
the last PAUSE burst between the previous re-plan's resume, or the run start, and t_s) until every drone has its new route (the latest of each drone's first EXECUTE in
(t_s, t_s + WINDOW]).  paired_metrics.py shifts the oracle's coverage curve and
makespan by these intervals (falling back to the solve time alone where a run has no
row here).

Writes results/paired_analysis/oracle_freeze.csv: run, t_solve, solve_s, t_freeze,
t_resume, freeze_s (times in s from the run's first pose).

    python3 metric_scripts/oracle_freeze.py results/campaign_S1_FailRun ... (inside the container)
"""
import argparse
import csv
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from evaluate_metrics import read_bag  # noqa: E402
from paired_runs import _cache_path, _run_drones, iter_run_dirs  # noqa: E402

_EXECUTE, _PAUSE = 0, 3
WINDOW = 20.0
OUT = Path(__file__).resolve().parent.parent / 'results' / 'paired_analysis' / 'oracle_freeze.csv'


def freezes(run_dir: Path, rec: dict) -> list:
    solves = (rec.get('bag') or {}).get('oracle_solves') or []
    if not solves:
        return []
    records = read_bag(run_dir / 'bag', _run_drones(run_dir, rec['mission']))
    t0 = min(r.poses[0][0] for r in records.values() if r.poses)
    acts = {ns: sorted((t - t0, a) for t, a in r.mission_update_actions)
            for ns, r in records.items()}
    rows = []
    prev_resume = float('-inf')
    for ts, d in sorted(solves):
        pauses = [t for seq in acts.values() for t, a in seq if a == _PAUSE and ts - WINDOW <= t <= ts]
        if not pauses:
            # S2 N=4 r5, N=5 r5/r8: the oracle paused the fleet ~50 s before its solve
            pauses = [t for seq in acts.values() for t, a in seq
                      if a == _PAUSE and prev_resume < t <= ts]
            # keep only the oracle's own PAUSE burst (the last one before the solve), not
            # e.g. the initial auction's PAUSE at mission start
            pauses = [t for t in pauses if t >= max(pauses) - 2.0] if pauses else []
        # each drone's first EXECUTE after the solve (its new route); later ones, e.g. an
        # S4 panel re-auction, are not part of this re-plan
        firsts = [next((t for t, a in seq if a == _EXECUTE and ts < t <= ts + WINDOW), None)
                  for seq in acts.values()]
        firsts = [t for t in firsts if t is not None]
        t_f = min(pauses) if pauses else ts - d
        t_r = max(firsts) if firsts else ts
        prev_resume = t_r
        rows.append({'run': rec['run'], 't_solve': ts, 'solve_s': d, 't_freeze': round(t_f, 3),
                     't_resume': round(t_r, 3), 'freeze_s': round(t_r - t_f, 3)})
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('campaigns', nargs='+', type=Path)
    ap.add_argument('--out', type=Path, default=OUT)
    args = ap.parse_args()
    rows = []
    for camp in args.campaigns:
        for rd in iter_run_dirs(camp):
            if not rd.name.split('_r')[0].endswith('_oracle') and '_oracle_r' not in rd.name:
                continue
            cp = _cache_path(rd)
            if not cp.exists():
                continue
            try:
                rows += freezes(rd, json.loads(cp.read_text()))
            except Exception as e:  # noqa: BLE001
                print(f'{rd.name}: {e}', file=sys.stderr)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=['run', 't_solve', 'solve_s', 't_freeze', 't_resume', 'freeze_s'])
        w.writeheader()
        w.writerows(rows)
    fs = [r['freeze_s'] for r in rows]
    print(f'{len(rows)} re-plans in {len({r["run"] for r in rows})} runs; '
          f'freeze median {sorted(fs)[len(fs)//2]:.1f} s, min {min(fs):.1f}, max {max(fs):.1f}' if fs else 'none')


if __name__ == '__main__':
    main()
