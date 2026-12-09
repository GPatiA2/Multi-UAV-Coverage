#!/usr/bin/env python3
"""plot_resilience_absolute.py -- paper Table 3 (win/tie/loss summary) and Figure 6
(absolute values per method) from a paired_analysis.py output directory.

  table3_summary.tex      per comparison (vs hybrid, CBBA, oracle) and primary metric:
                          cells (scenario, N) where the auction is significantly better /
                          not different / significantly worse (Wilcoxon + Holm, p < 0.05)
  resilience_abs.pdf/png  rows rho, sigma_H, Delta T_OR; columns S1-S4; one line per
                          method, mean +- 95 % t interval over the repetitions, x = N.
                          Along the top of each panel, above each N, the initials of the
                          methods the auction beats significantly (H hybrid, C CBBA); a
                          dagger marks a significant loss.

Usage: python3 metric_scripts/plot_resilience_absolute.py results/paired_analysis_v2_common
"""

import argparse
import csv
import math
import statistics
import sys
from collections import defaultdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import paired_metrics as pm  # noqa: E402

METRICS = ('rho', 'sigma_H', 'dT_oracle')
SCEN = ('S1', 'S2', 'S3', 'S4')
COMPARE = (('centralized', 'Hybrid~\\cite{MarcoPaper}'), ('cbba', 'CBBA'), ('oracle', 'Oracle'))
# same colors as the delta figure (dataviz reference palette, light)
STYLE = {
    'decentralized': dict(color='#111111', marker='s', lw=2.2, ls='-', label='Auction', zorder=5),
    'centralized': dict(color='#2a78d6', marker='o', lw=1.4, ls='-', label='Hybrid', zorder=3),
    'cbba': dict(color='#eb6834', marker='^', lw=1.4, ls='-', label='CBBA', zorder=3),
    'oracle': dict(color='#999999', marker='', lw=1.2, ls='--', label='Oracle', zorder=2),
}
INITIAL = {'centralized': 'H', 'cbba': 'C'}


def t_ci(xs):
    from scipy import stats
    m = statistics.mean(xs)
    if len(xs) < 2:
        return m, 0.0
    return m, stats.t.ppf(0.975, len(xs) - 1) * statistics.stdev(xs) / math.sqrt(len(xs))


def load(d: Path):
    runs = list(csv.DictReader((d / 'runs.csv').open()))
    stats = list(csv.DictReader((d / 'paired_stats.csv').open()))
    return runs, stats


def verdict(row, metric):
    p = float(row['p_holm']) if row.get('p_holm') else float('nan')
    if math.isnan(p) or p >= 0.05:
        return 0
    better = (float(row['mean_d']) > 0) == pm.RUN_METRICS[metric].higher_is_better
    return 1 if better else -1


def summary_table(stats) -> str:
    labels = {m: pm.RUN_METRICS[m].label for m in METRICS}
    lines = [r'\begin{table}[htbp]', r'\centering',
             r'\caption{Paired comparison of the auction with each method on the primary '
             r'resilience metrics: number of cells (scenario, $N$) in which the auction is '
             r'significantly better / not significantly different / significantly worse '
             r'(two-sided Wilcoxon signed-rank test, Holm-corrected, $p < 0.05$; 10 paired '
             r'repetitions per cell). $\Delta T_{\mathrm{OR}}$ is not defined against the oracle '
             r'itself; S3 has no oracle.}',
             r'\label{tab:resilience_paired}',
             r'\begin{tabular}{l' + 'c' * len(METRICS) + '}', r'\toprule',
             'Auction vs. & ' + ' & '.join(labels[m] for m in METRICS) + r' \\', r'\midrule']
    for other, name in COMPARE:
        cells = []
        for m in METRICS:
            rows = [r for r in stats if r['metric'] == m and r['other'] == other]
            if not rows:
                cells.append('---')
                continue
            v = [verdict(r, m) for r in rows]
            cells.append(f'{v.count(1)} / {v.count(0)} / {v.count(-1)}')
        lines.append(f'{name} & ' + ' & '.join(cells) + r' \\')
    lines += [r'\bottomrule', r'\end{tabular}', r'\end{table}', '']
    return '\n'.join(lines)


def figure(runs, stats, path: Path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    vals = defaultdict(list)
    for r in runs:
        for m in METRICS:
            if r.get(m):
                vals[(m, r['scenario'], r['method'], int(r['n']))].append(float(r[m]))
    sig = {(r['metric'], r['scenario'], int(r['n']), r['other']): verdict(r, r['metric'])
           for r in stats if r['metric'] in METRICS}

    fig, axes = plt.subplots(len(METRICS), len(SCEN), figsize=(10, 7.0), sharex=True,
                             squeeze=False)
    for i, m in enumerate(METRICS):
        mt = pm.RUN_METRICS[m]
        for j, sc in enumerate(SCEN):
            ax = axes[i][j]
            drew = False
            for meth, st in STYLE.items():
                ns = sorted(n for (mm, s, me, n) in vals if mm == m and s == sc and me == meth)
                if not ns:
                    continue
                ys, es = zip(*(t_ci(vals[(m, sc, meth, n)]) for n in ns))
                ax.errorbar(ns, ys, yerr=es, color=st['color'], marker=st['marker'], ms=4.5,
                            lw=st['lw'], ls=st['ls'], capsize=2, zorder=st['zorder'],
                            label=st['label'])
                drew = True
                if meth == 'decentralized':
                    # significance strip along the top of the panel, clear of the data
                    tr = matplotlib.transforms.blended_transform_factory(ax.transData, ax.transAxes)
                    for n in ns:
                        txt = ' '.join(INITIAL[o] if sig.get((m, sc, n, o)) == 1 else
                                       '\u2020' + INITIAL[o]
                                       for o in INITIAL if sig.get((m, sc, n, o)) in (1, -1))
                        if txt:
                            ax.text(n, 1.0, txt, transform=tr, ha='center', va='bottom',
                                    fontsize=7, fontweight='bold')
            if not drew:
                ax.text(0.5, 0.5, 'no oracle in S3', transform=ax.transAxes, ha='center',
                        va='center', color='#999999', fontsize=8)
                ax.set_yticks([])
                ax.spines[['top', 'right', 'left']].set_visible(False)
            else:
                ax.grid(axis='y', color='#e5e5e5', lw=0.6)
                ax.spines[['top', 'right']].set_visible(False)
            ax.set_xticks([2, 3, 4, 5])
            if i == 0:
                ax.set_title(sc, fontsize=10, pad=14)
            if j == 0:
                arrow = '↑' if mt.higher_is_better else '↓'
                ax.set_ylabel(f'{mt.label} ({arrow} better)', fontsize=9)
            if i == len(METRICS) - 1:
                ax.set_xlabel('$N$')
    handles, labels = axes[0][0].get_legend_handles_labels()
    fig.legend(handles, labels, loc='lower center', ncol=len(labels), frameon=False, fontsize=8.5)
    fig.tight_layout(rect=(0, 0.05, 1, 1))
    fig.savefig(path.with_suffix('.pdf'))
    fig.savefig(path.with_suffix('.png'), dpi=200)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('analysis_dir', type=Path)
    ap.add_argument('--out', type=Path, default=None, help='output dir (default: analysis_dir)')
    args = ap.parse_args()
    out = args.out or args.analysis_dir
    out.mkdir(parents=True, exist_ok=True)
    runs, stats = load(args.analysis_dir)
    runs = [r for r in runs if r['method'] in STYLE]
    (out / 'table3_summary.tex').write_text(summary_table(stats))
    figure(runs, stats, out / 'resilience_abs')
    print((out / 'table3_summary.tex').read_text())


if __name__ == '__main__':
    main()
