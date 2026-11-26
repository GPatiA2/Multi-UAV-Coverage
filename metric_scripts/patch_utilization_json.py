#!/usr/bin/env python3
"""Patch utilization_curves.json with a subset of re-run directories.

Instead of re-reading every bag, this script:
  1. Loads the existing JSON cache.
  2. Drops entries whose `name` matches a given set of run directories.
  3. Reads the bag(s) for only those directories.
  4. Merges the fresh entries back in and saves.

Usage:
    python3 metric_scripts/patch_utilization_json.py \\
        --group  run_1_drone_failure \\
        --runs   FailRun_FailRun_count3_decentralized \\
                 FailRun_FailRun_count5_decentralized \\
        [--json  utilization_curves.json] \\
        [--results-dir results/]

`--runs` accepts stem names (no _rN suffix) — all repetitions under that stem
are replaced.  You can also pass exact _rN names to replace individual reps.
"""

import argparse
import sys
from pathlib import Path

SCRIPT_DIR = Path(__file__).parent
PROJECT_DIR = SCRIPT_DIR.parent
sys.path.insert(0, str(SCRIPT_DIR))

# Re-use the helpers already in plot_utilization
import plot_utilization as pu


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--group', required=True,
                    help='Result group directory name, e.g. run_1_drone_failure')
    ap.add_argument('--runs', nargs='+', required=True,
                    help='Run name stem(s) to replace (without _rN suffix, or exact _rN names)')
    ap.add_argument('--json', type=Path,
                    default=PROJECT_DIR / 'utilization_curves.json',
                    help='Path to the JSON cache to patch (default: utilization_curves.json)')
    ap.add_argument('--results-dir', type=Path,
                    default=PROJECT_DIR / 'results',
                    help='Root results directory (default: results/)')
    args = ap.parse_args()

    # ── 1. Load existing cache ────────────────────────────────────────────
    if not args.json.exists():
        print(f'[patch] JSON not found: {args.json}', file=sys.stderr)
        sys.exit(1)
    curves = pu.load_json(args.json)
    print(f'[patch] loaded {len(curves)} entries from {args.json}')

    # ── 2. Build the set of names to drop ────────────────────────────────
    # Accept both stems (FailRun_FailRun_count3_decentralized) and exact
    # rep names (FailRun_FailRun_count3_decentralized_r1).
    stems = set(args.runs)
    def _matches(entry_name: str) -> bool:
        if entry_name in stems:
            return True
        # strip _rN suffix and check stem
        parts = entry_name.rsplit('_r', 1)
        if len(parts) == 2 and parts[1].isdigit():
            return parts[0] in stems
        return False

    before = len(curves)
    curves = [c for c in curves if not (c.get('group') == args.group
                                         and _matches(c.get('name', '')))]
    dropped = before - len(curves)
    print(f'[patch] dropped {dropped} old entries for group={args.group}')

    # ── 3. Resolve canonical group name and mode override ────────────────
    grp_name = args.group
    if grp_name in pu._CBBA_GROUP_MAP:
        canonical_grp = pu._CBBA_GROUP_MAP[grp_name]
        mode_override = 'decentralized_cbba'
    elif grp_name in pu.CATEGORY_LABELS:
        canonical_grp = grp_name
        mode_override = None
    else:
        print(f'[patch] unknown group: {grp_name}', file=sys.stderr)
        sys.exit(1)

    # ── 4. Re-read only the specified run directories ────────────────────
    grp_dir = args.results_dir / grp_name
    if not grp_dir.is_dir():
        print(f'[patch] group directory not found: {grp_dir}', file=sys.stderr)
        sys.exit(1)

    new_entries = []
    all_run_dirs = sorted(d for d in grp_dir.iterdir() if d.is_dir())
    targets = [d for d in all_run_dirs if _matches(d.name)]

    if not targets:
        print(f'[patch] no matching run directories found in {grp_dir}', file=sys.stderr)
        sys.exit(1)

    print(f'[patch] reading {len(targets)} run director(ies)...')
    for run_dir in targets:
        print(f'  reading {run_dir.name}', flush=True)
        result = pu.process_run(grp_dir, run_dir,
                                canonical_group=canonical_grp,
                                mode_override=mode_override)
        if result:
            new_entries.append(result)
        else:
            print(f'  [skip] {run_dir.name}: process_run returned None', file=sys.stderr)

    print(f'[patch] added {len(new_entries)} fresh entries')

    # ── 5. Merge and save ────────────────────────────────────────────────
    curves.extend(new_entries)
    pu.save_json(curves, args.json)
    print(f'[patch] JSON updated: {len(curves)} total entries')


if __name__ == '__main__':
    main()
