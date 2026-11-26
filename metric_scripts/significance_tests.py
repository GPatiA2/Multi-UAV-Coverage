#!/usr/bin/env python3
"""
significance_tests.py -- Mann-Whitney U tests for makespan and fairness
comparisons between centralized and decentralized architectures.

Reads metrics.yaml files produced by run_experiments.py / evaluate_metrics.py.
Subdirectory names must contain '_centralized_' or '_decentralized_' tokens for
auto-detection; architectures may also be supplied via explicit --centralized /
--decentralized directory pairs.

Usage
-----
    # Auto-detect both architectures from mixed result directories:
    python3 metric_scripts/significance_tests.py --dirs results/3_areas_no_failure results/3_area_drone_failure

    # Explicit pairing of two directories (one arch each):
    python3 metric_scripts/significance_tests.py \\
        --centralized results/1_area_powell_no_failure \\
        --decentralized results/3_areas_no_failure     \\
        --label "3-area no-failure"

    # All auto-detectable results directories at once (default when no args):
    python3 metric_scripts/significance_tests.py

    # Filter to specific fleet sizes and metrics:
    python3 metric_scripts/significance_tests.py --count 3 4 5 --metric makespan fairness

    # Export results as CSV:
    python3 metric_scripts/significance_tests.py --csv significance_results.csv
"""

__authors__ = 'Guillermo GP-Lenza'
__license__ = 'BSD-3-Clause'

import argparse
import csv
import re
import sys
from collections import defaultdict
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np
import yaml
from scipy.stats import mannwhitneyu

# ---------------------------------------------------------------------------
# Paths
# ---------------------------------------------------------------------------

SCRIPT_DIR   = Path(__file__).parent
PROJECT_DIR  = SCRIPT_DIR.parent
RESULTS_ROOT = PROJECT_DIR / 'results' / 'used'

# Directories that contain mixed _centralized_ / _decentralized_ subdirs and
# are therefore candidates for auto-detection.  Listed in display order.
AUTO_DETECT_DIRS = [
    '3_areas_no_failure',
    '3_area_drone_failure',
    '3_area_drone_panel_failure',
    '3_area_multi_panel_failure',
    '3_areas_multi_drone_failure',
]

# Metrics available in every metrics.yaml
AVAILABLE_METRICS = ('makespan', 'fairness', 'utilization', 'reassignment', 'convergence')
DEFAULT_METRICS   = ('makespan', 'fairness')

# Significance threshold
DEFAULT_ALPHA = 0.05

# Minimum group size to attempt a test (below this, skip and warn)
MIN_N = 3


# ---------------------------------------------------------------------------
# Data loading
# ---------------------------------------------------------------------------

def _parse_subdir(subdir_name: str) -> Optional[Dict]:
    """
    Extract (architecture, count, rep) from a run subdirectory name.

    Expected pattern anywhere in the name:
        count<N>  _centralized_ / _decentralized_  _r<N>
    Returns None if the required tokens are not found (subdir is skipped).
    """
    count_m = re.search(r'count(\d+)', subdir_name)
    arch_m  = re.search(r'_(centralized|decentralized)(?:_|$)', subdir_name)
    rep_m   = re.search(r'_r(\d+)(?:_|$)', subdir_name)

    if count_m is None or arch_m is None:
        return None

    return {
        'architecture': arch_m.group(1),
        'count':        int(count_m.group(1)),
        'rep':          int(rep_m.group(1)) if rep_m else None,
    }


def load_runs_from_dir(results_dir: Path, scenario_label: Optional[str] = None) -> List[Dict]:
    """
    Scan a results directory for metrics.yaml files.

    Each subdirectory is parsed for architecture/count/rep tokens.  Subdirs
    without recognisable tokens are silently skipped (they may be single-arch
    directories supplied via --centralized / --decentralized).

    Returns a flat list of dicts, one per run:
        {scenario, architecture, count, rep, makespan, fairness, utilization,
         reassignment, convergence}
    """
    label = scenario_label or results_dir.name
    runs = []
    for subdir in sorted(results_dir.iterdir()):
        if not subdir.is_dir():
            continue
        metrics_file = subdir / 'metrics.yaml'
        if not metrics_file.exists():
            continue
        try:
            data = yaml.safe_load(metrics_file.read_text())
        except yaml.YAMLError as exc:
            print(f'[significance] warning: cannot parse {metrics_file}: {exc}', file=sys.stderr)
            continue

        meta = _parse_subdir(subdir.name)
        if meta is None:
            continue

        runs.append({
            'scenario':      label,
            'architecture':  meta['architecture'],
            'count':         meta['count'],
            'rep':           meta['rep'],
            'makespan':      data.get('makespan'),
            'fairness':      data.get('fairness'),
            'utilization':   data.get('utilization'),
            'reassignment':  data.get('reassignment'),
            'convergence':   data.get('convergence'),
        })
    return runs


def load_runs_explicit(cent_dir: Path, dec_dir: Path,
                       scenario_label: str) -> List[Dict]:
    """
    Load two single-architecture directories and label them explicitly.

    Subdirectory names in each directory need not contain architecture tokens —
    the architecture is taken from the argument, not the name.  count and rep
    are still parsed from the subdir name; if absent, count=None is used and
    all runs are grouped as one fleet-size bucket.
    """
    def _load_single(directory: Path, arch: str) -> List[Dict]:
        runs = []
        for subdir in sorted(directory.iterdir()):
            if not subdir.is_dir():
                continue
            metrics_file = subdir / 'metrics.yaml'
            if not metrics_file.exists():
                continue
            try:
                data = yaml.safe_load(metrics_file.read_text())
            except yaml.YAMLError:
                continue

            count_m = re.search(r'count(\d+)', subdir.name)
            rep_m   = re.search(r'_r(\d+)(?:_|$)', subdir.name)

            runs.append({
                'scenario':     scenario_label,
                'architecture': arch,
                'count':        int(count_m.group(1)) if count_m else None,
                'rep':          int(rep_m.group(1)) if rep_m else None,
                'makespan':     data.get('makespan'),
                'fairness':     data.get('fairness'),
                'utilization':  data.get('utilization'),
                'reassignment': data.get('reassignment'),
                'convergence':  data.get('convergence'),
            })
        return runs

    return _load_single(cent_dir, 'centralized') + _load_single(dec_dir, 'decentralized')


# ---------------------------------------------------------------------------
# Statistical tests
# ---------------------------------------------------------------------------

def _rank_biserial(U: float, n1: int, n2: int) -> float:
    """Effect size: rank-biserial correlation from U statistic.

    r = 1 - 2U / (n1 * n2)
    Values: +1 = all centralized > all decentralized; -1 = all dec > all cent.
    """
    return float(1.0 - 2.0 * U / (n1 * n2))


def run_tests(runs: List[Dict], metrics: Tuple[str, ...],
              counts: Optional[List[int]], alpha: float
              ) -> List[Dict]:
    """
    Group runs by (scenario, count) and run MWU for each metric.

    Returns a list of result dicts — one per (scenario, count, metric) triplet
    where at least MIN_N observations exist on both sides.
    """
    # Group by (scenario, count)
    groups: Dict[Tuple, Dict[str, List]] = defaultdict(
        lambda: {'centralized': defaultdict(list), 'decentralized': defaultdict(list)}
    )
    for run in runs:
        key = (run['scenario'], run['count'])
        arch = run['architecture']
        for m in AVAILABLE_METRICS:
            val = run.get(m)
            if val is not None:
                groups[key][arch][m].append(float(val))

    results = []
    for (scenario, count), arches in sorted(groups.items()):
        if counts is not None and count not in counts:
            continue
        cent = arches['centralized']
        dec  = arches['decentralized']

        for metric in metrics:
            c_vals = cent.get(metric, [])
            d_vals = dec.get(metric, [])

            if len(c_vals) < MIN_N or len(d_vals) < MIN_N:
                results.append({
                    'scenario':    scenario,
                    'count':       count,
                    'metric':      metric,
                    'n_cent':      len(c_vals),
                    'n_dec':       len(d_vals),
                    'skipped':     True,
                    'skip_reason': f'too few observations (cent={len(c_vals)}, dec={len(d_vals)}, min={MIN_N})',
                })
                continue

            c_arr = np.array(c_vals)
            d_arr = np.array(d_vals)

            stat, p = mannwhitneyu(c_arr, d_arr, alternative='two-sided')
            r = _rank_biserial(stat, len(c_arr), len(d_arr))
            significant = p < alpha

            results.append({
                'scenario':    scenario,
                'count':       count,
                'metric':      metric,
                'n_cent':      len(c_arr),
                'n_dec':       len(d_arr),
                'skipped':     False,
                'U':           float(stat),
                'p':           float(p),
                'r':           float(r),           # rank-biserial correlation
                'median_cent': float(np.median(c_arr)),
                'median_dec':  float(np.median(d_arr)),
                'mean_cent':   float(np.mean(c_arr)),
                'mean_dec':    float(np.mean(d_arr)),
                'significant': significant,
                'alpha':       alpha,
            })

    return results


# ---------------------------------------------------------------------------
# Display
# ---------------------------------------------------------------------------

_COL_W = {
    'scenario': 28,
    'count':     5,
    'metric':    12,
    'n':         4,
    'U':         8,
    'p':         8,
    'r':         6,
    'median':   10,
    'sig':       4,
}

def _sig_stars(p: float, alpha: float) -> str:
    if p < alpha / 10:
        return '**'
    if p < alpha:
        return '*'
    return 'ns'


def _effect_label(r: float) -> str:
    """Cohen's (1988) thresholds translated to rank-biserial: small ≥.1, medium ≥.3, large ≥.5."""
    a = abs(r)
    if a >= 0.5:
        return 'large'
    if a >= 0.3:
        return 'medium'
    if a >= 0.1:
        return 'small'
    return 'negligible'


def print_results(results: List[Dict], alpha: float) -> None:
    # Header
    hdr = (
        f"{'Scenario':<28}  {'N':>1}  {'Metric':<12}  "
        f"{'n_c':>3}  {'n_d':>3}  {'U':>8}  {'p':>8}  {'r':>6}  "
        f"{'Med_C':>9}  {'Med_D':>9}  {'Sig':>3}  Effect"
    )
    sep = '-' * len(hdr)
    print()
    print(sep)
    print(hdr)
    print(sep)

    last_scenario = None
    for row in results:
        # Blank line between scenarios
        if row['scenario'] != last_scenario and last_scenario is not None:
            print()
        last_scenario = row['scenario']

        scenario = row['scenario']
        count    = str(row['count']) if row['count'] is not None else '?'
        metric   = row['metric']

        if row.get('skipped'):
            print(
                f"  {scenario:<26}  {count:>1}  {metric:<12}  "
                f"{'–':>3}  {'–':>3}  {'(skipped: ' + row['skip_reason'] + ')'}"
            )
            continue

        sig   = _sig_stars(row['p'], alpha)
        eff   = _effect_label(row['r'])
        # r = 1 - 2U/(n1*n2): r > 0 when U is small → cent rarely exceeds dec
        # → centralized values tend to be LOWER.
        r_dir = '(cent<dec)' if row['r'] > 0 else '(dec<cent)'

        # Annotate which architecture is lower (better makespan = lower is better;
        # fairness: higher is better — handled by r direction)
        print(
            f"  {scenario:<26}  {count:>1}  {metric:<12}  "
            f"{row['n_cent']:>3}  {row['n_dec']:>3}  "
            f"{row['U']:>8.2f}  {row['p']:>8.4f}  {row['r']:>+6.3f}  "
            f"{row['median_cent']:>9.3f}  {row['median_dec']:>9.3f}  "
            f"{sig:>3}  {eff} {r_dir}"
        )

    print(sep)
    print(
        f"\nα = {alpha}  |  * p < α   ** p < α/10   ns = not significant\n"
        f"r = rank-biserial correlation [r = 1 − 2U/(n₁n₂)]: |r| ≥ .1 small, ≥ .3 medium, ≥ .5 large\n"
        f"r > 0 → centralized ranks LOWER (smaller values);  r < 0 → centralized ranks HIGHER\n"
        f"For makespan (lower = faster): r > 0 means centralized is faster (cent < dec)\n"
        f"For fairness (higher = better): r < 0 means centralized is fairer (cent > dec)\n"
    )

    # Summary of significant findings
    sig_rows = [r for r in results if not r.get('skipped') and r.get('significant')]
    ns_rows  = [r for r in results if not r.get('skipped') and not r.get('significant')]

    print(f"{'=' * 60}")
    print(f"  SUMMARY: {len(sig_rows)} significant, {len(ns_rows)} non-significant, "
          f"{sum(1 for r in results if r.get('skipped'))} skipped")
    if sig_rows:
        print(f"\n  Significant results (p < {alpha}):")
        for row in sig_rows:
            direction = 'cent < dec' if row['r'] > 0 else 'dec < cent'
            print(f"    [{row['scenario']} | n={row['count']} | {row['metric']}]  "
                  f"p={row['p']:.4f}  r={row['r']:+.3f} ({direction}, {_effect_label(row['r'])})")
    print()


# ---------------------------------------------------------------------------
# Degradation ratio analysis
# ---------------------------------------------------------------------------

# Scenarios treated as no-failure baselines for degradation computation.
# Each entry maps a scenario label (as stored in run dicts) to the set of
# failure scenario labels it serves as baseline for.
BASELINE_SCENARIO = '3_areas_no_failure'

# Which failure scenarios to compare against the baseline (must match the
# scenario labels assigned by load_runs_from_dir, i.e. the directory name).
FAILURE_SCENARIOS = [
    '3_area_drone_failure',
    '3_area_drone_panel_failure',
    '3_area_multi_panel_failure',
    '3_areas_multi_drone_failure',
]

# Human-readable labels for the failure scenarios
FAILURE_LABELS = {
    '3_area_drone_failure':       'Drone failure',
    '3_area_drone_panel_failure': 'Drone + panel failure',
    '3_area_multi_panel_failure': 'Multi-panel failure',
    '3_areas_multi_drone_failure':'Multi-drone failure',
}


def compute_degradation_ratios(all_runs: List[Dict]) -> List[Dict]:
    """
    For each failure run, compute makespan_ratio = makespan / baseline_median,
    where the baseline median is taken over all no-failure runs with the same
    (architecture, count).

    Returns a flat list of dicts — one per failure run — containing:
        {scenario, architecture, count, rep, makespan_ratio,
         baseline_median, raw_makespan}
    Runs with null makespan, or whose (arch, count) has no baseline, are skipped.
    """
    # Build baseline lookup: (arch, count) → median makespan
    baseline: Dict[Tuple, float] = {}
    for run in all_runs:
        if run['scenario'] != BASELINE_SCENARIO:
            continue
        if run['makespan'] is None:
            continue
        key = (run['architecture'], run['count'])
        baseline.setdefault(key, [])
        baseline[key].append(run['makespan'])              # type: ignore[arg-type]
    baseline_medians: Dict[Tuple, float] = {
        k: float(np.median(v)) for k, v in baseline.items()
    }

    ratios: List[Dict] = []
    for run in all_runs:
        if run['scenario'] not in FAILURE_SCENARIOS:
            continue
        if run['makespan'] is None:
            continue
        key = (run['architecture'], run['count'])
        bmed = baseline_medians.get(key)
        if bmed is None or bmed == 0:
            continue
        ratios.append({
            'scenario':        run['scenario'],
            'architecture':    run['architecture'],
            'count':           run['count'],
            'rep':             run['rep'],
            'makespan_ratio':  run['makespan'] / bmed,
            'baseline_median': bmed,
            'raw_makespan':    run['makespan'],
        })

    return ratios


def run_degradation_tests(ratio_runs: List[Dict],
                          counts: Optional[List[int]],
                          alpha: float) -> List[Dict]:
    """
    Group ratio runs by (scenario, count) and run MWU:
        centralized degradation ratios  vs  decentralized degradation ratios.

    A higher ratio = more degraded.  r > 0 (U small) → centralized ratios are
    lower → centralized degrades LESS.  r < 0 → decentralized degrades less.
    """
    groups: Dict[Tuple, Dict[str, List[float]]] = defaultdict(
        lambda: {'centralized': [], 'decentralized': []}
    )
    for run in ratio_runs:
        if counts is not None and run['count'] not in counts:
            continue
        key = (run['scenario'], run['count'])
        groups[key][run['architecture']].append(run['makespan_ratio'])

    results: List[Dict] = []
    for (scenario, count), arches in sorted(groups.items()):
        c_vals = np.array(arches['centralized'])
        d_vals = np.array(arches['decentralized'])

        if len(c_vals) < MIN_N or len(d_vals) < MIN_N:
            results.append({
                'scenario':    scenario,
                'count':       count,
                'n_cent':      len(c_vals),
                'n_dec':       len(d_vals),
                'skipped':     True,
                'skip_reason': f'too few observations (cent={len(c_vals)}, dec={len(d_vals)}, min={MIN_N})',
            })
            continue

        stat, p = mannwhitneyu(c_vals, d_vals, alternative='two-sided')
        r = _rank_biserial(stat, len(c_vals), len(d_vals))

        results.append({
            'scenario':       scenario,
            'count':          count,
            'n_cent':         len(c_vals),
            'n_dec':          len(d_vals),
            'skipped':        False,
            'U':              float(stat),
            'p':              float(p),
            'r':              float(r),
            'median_ratio_c': float(np.median(c_vals)),
            'median_ratio_d': float(np.median(d_vals)),
            'significant':    p < alpha,
            'alpha':          alpha,
        })

    return results


def print_degradation_results(results: List[Dict], alpha: float,
                              baseline: str = BASELINE_SCENARIO) -> None:
    """Print degradation ratio test results."""
    print()
    print('=' * 80)
    print(f'  DEGRADATION RATIO TESTS  (failure makespan / no-failure median)')
    print(f'  Baseline: {baseline}')
    print('=' * 80)

    hdr = (
        f"{'Scenario':<28}  {'N':>1}  {'n_c':>3}  {'n_d':>3}  "
        f"{'U':>8}  {'p':>8}  {'r':>6}  "
        f"{'Ratio_C':>8}  {'Ratio_D':>8}  {'Sig':>3}  Who degrades less"
    )
    sep = '-' * len(hdr)
    print(hdr)
    print(sep)

    last_scenario = None
    for row in results:
        if row['scenario'] != last_scenario and last_scenario is not None:
            print()
        last_scenario = row['scenario']

        scenario = FAILURE_LABELS.get(row['scenario'], row['scenario'])
        count    = str(row['count']) if row['count'] is not None else '?'

        if row.get('skipped'):
            print(
                f"  {scenario:<26}  {count:>1}  {'–':>3}  {'–':>3}  "
                f"(skipped: {row['skip_reason']})"
            )
            continue

        sig = _sig_stars(row['p'], alpha)
        # r > 0 → centralized ratio LOWER → centralized degrades less
        # r < 0 → decentralized ratio lower → decentralized degrades less
        if abs(row['r']) < 0.1:
            winner = 'no difference'
        elif row['r'] > 0:
            winner = f"cent less degraded (×{row['median_ratio_c']:.2f} vs ×{row['median_ratio_d']:.2f})"
        else:
            winner = f"dec  less degraded (×{row['median_ratio_d']:.2f} vs ×{row['median_ratio_c']:.2f})"

        print(
            f"  {scenario:<26}  {count:>1}  {row['n_cent']:>3}  {row['n_dec']:>3}  "
            f"{row['U']:>8.2f}  {row['p']:>8.4f}  {row['r']:>+6.3f}  "
            f"{row['median_ratio_c']:>8.3f}  {row['median_ratio_d']:>8.3f}  "
            f"{sig:>3}  {winner}"
        )

    print(sep)
    sig_rows = [r for r in results if not r.get('skipped') and r.get('significant')]
    ns_rows  = [r for r in results if not r.get('skipped') and not r.get('significant')]
    print(
        f"\nα = {alpha}  |  * p < α   ** p < α/10   ns = not significant\n"
        f"r = rank-biserial correlation: r > 0 → centralized degrades LESS (lower ratio)\n"
        f"                               r < 0 → decentralized degrades LESS\n"
        f"Ratio = failure makespan / no-failure median for same (architecture, fleet size)\n"
    )
    print(f"{'=' * 60}")
    print(f"  SUMMARY: {len(sig_rows)} significant, {len(ns_rows)} non-significant, "
          f"{sum(1 for r in results if r.get('skipped'))} skipped")
    if sig_rows:
        print(f"\n  Significant degradation differences (p < {alpha}):")
        for row in sig_rows:
            direction = 'cent degrades less' if row['r'] > 0 else 'dec degrades less'
            print(f"    [{FAILURE_LABELS.get(row['scenario'], row['scenario'])} | n={row['count']}]  "
                  f"p={row['p']:.4f}  r={row['r']:+.3f}  "
                  f"cent×{row['median_ratio_c']:.2f}  dec×{row['median_ratio_d']:.2f}  "
                  f"({direction})")
    print()


# ---------------------------------------------------------------------------
# CSV export
# ---------------------------------------------------------------------------

def export_csv(results: List[Dict], path: Path) -> None:
    fieldnames = [
        'scenario', 'count', 'metric',
        'n_cent', 'n_dec',
        'U', 'p', 'r',
        'median_cent', 'median_dec',
        'mean_cent', 'mean_dec',
        'significant', 'alpha',
        'skipped', 'skip_reason',
    ]
    with path.open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames, extrasaction='ignore')
        writer.writeheader()
        writer.writerows(results)
    print(f'[significance] results written to {path}')


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main() -> None:
    parser = argparse.ArgumentParser(
        description='Mann-Whitney U significance tests on metrics.yaml files.',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__,
    )

    # Input sources (mutually usable — all runs are pooled before grouping)
    src = parser.add_argument_group('input sources')
    src.add_argument(
        '--dirs', nargs='+', type=Path, default=None, metavar='DIR',
        help='Result directories with mixed _centralized_ / _decentralized_ subdirs. '
             'Defaults to the AUTO_DETECT_DIRS list when no input flags are given.',
    )
    src.add_argument(
        '--centralized', type=Path, default=None, metavar='DIR',
        help='Directory of centralized-only runs (use with --decentralized).',
    )
    src.add_argument(
        '--decentralized', type=Path, default=None, metavar='DIR',
        help='Directory of decentralized-only runs (use with --centralized).',
    )
    src.add_argument(
        '--label', type=str, default=None,
        help='Scenario label for --centralized / --decentralized pair (default: parent dir name).',
    )

    # Filters
    flt = parser.add_argument_group('filters')
    flt.add_argument(
        '--metric', nargs='+', default=list(DEFAULT_METRICS),
        choices=list(AVAILABLE_METRICS),
        help=f'Metrics to test (default: {" ".join(DEFAULT_METRICS)}).',
    )
    flt.add_argument(
        '--count', nargs='+', type=int, default=None, metavar='N',
        help='Fleet sizes to include (default: all).',
    )

    # Statistics
    stat = parser.add_argument_group('statistics')
    stat.add_argument(
        '--alpha', type=float, default=DEFAULT_ALPHA,
        help=f'Significance level (default: {DEFAULT_ALPHA}).',
    )

    # Output
    out = parser.add_argument_group('output')
    out.add_argument(
        '--csv', type=Path, default=None, metavar='FILE',
        help='Export test results to a CSV file.',
    )

    args = parser.parse_args()

    # ------------------------------------------------------------------
    # Collect runs
    # ------------------------------------------------------------------
    all_runs: List[Dict] = []

    if args.centralized is not None or args.decentralized is not None:
        # Explicit pair mode
        if args.centralized is None or args.decentralized is None:
            parser.error('--centralized and --decentralized must be used together.')
        cent_dir = args.centralized
        dec_dir  = args.decentralized
        if not cent_dir.exists():
            parser.error(f'Centralized directory not found: {cent_dir}')
        if not dec_dir.exists():
            parser.error(f'Decentralized directory not found: {dec_dir}')
        label = args.label or f'{cent_dir.name} vs {dec_dir.name}'
        all_runs += load_runs_explicit(cent_dir, dec_dir, label)

    dirs_to_scan = args.dirs
    if dirs_to_scan is None and args.centralized is None:
        # Default: auto-detect from the known list
        dirs_to_scan = [RESULTS_ROOT / d for d in AUTO_DETECT_DIRS if (RESULTS_ROOT / d).exists()]
        if not dirs_to_scan:
            print('[significance] No result directories found under', RESULTS_ROOT, file=sys.stderr)
            sys.exit(1)

    if dirs_to_scan:
        for d in dirs_to_scan:
            if not d.exists():
                print(f'[significance] warning: directory not found, skipping: {d}', file=sys.stderr)
                continue
            runs = load_runs_from_dir(d)
            if not runs:
                print(f'[significance] warning: no parseable runs found in {d}', file=sys.stderr)
                continue
            all_runs += runs

    if not all_runs:
        print('[significance] No runs loaded. Check your --dirs / --centralized / --decentralized arguments.')
        sys.exit(1)

    n_cent = sum(1 for r in all_runs if r['architecture'] == 'centralized')
    n_dec  = sum(1 for r in all_runs if r['architecture'] == 'decentralized')
    print(f'[significance] loaded {len(all_runs)} runs  ({n_cent} centralized, {n_dec} decentralized)')

    # ------------------------------------------------------------------
    # Run tests
    # ------------------------------------------------------------------
    results = run_tests(
        all_runs,
        metrics=tuple(args.metric),
        counts=args.count,
        alpha=args.alpha,
    )

    # ------------------------------------------------------------------
    # Display & export
    # ------------------------------------------------------------------
    print_results(results, alpha=args.alpha)

    # Degradation ratio tests (always run when baseline scenario is present)
    baseline_present = any(r['scenario'] == BASELINE_SCENARIO for r in all_runs)
    failure_present  = any(r['scenario'] in FAILURE_SCENARIOS for r in all_runs)
    if baseline_present and failure_present:
        ratio_runs = compute_degradation_ratios(all_runs)
        deg_results = run_degradation_tests(ratio_runs, counts=args.count, alpha=args.alpha)
        print_degradation_results(deg_results, alpha=args.alpha)
    else:
        print(
            '[significance] Skipping degradation tests: need both '
            f'"{BASELINE_SCENARIO}" and at least one failure scenario in --dirs.'
        )

    if args.csv:
        export_csv(results, args.csv)


if __name__ == '__main__':
    main()
