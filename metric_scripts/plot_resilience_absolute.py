#!/usr/bin/env python3
"""plot_resilience_absolute.py -- paper Table 3 and the primary-metric figures from a
paired_analysis.py output directory.

  table3_means.tex        one row per cell (scenario, N); for rho, sigma_H and Delta T_OR
                          the mean of each method over the repetitions.  The best of the
                          hybrid, CBBA and the auction is in bold; a mark on the hybrid or
                          CBBA value says the paired difference with the auction is
                          significant (Wilcoxon + Holm, p < 0.05): * the auction is better,
                          dagger the method is better than the auction.
  table3_summary.tex      win / tie / loss counts of the auction per comparison and metric
  fig_rho_sigma.pdf/png   rho (top) and sigma_H (bottom) against N, one panel per scenario,
                          one line per method (mean) with a shaded 95 % t band
  fig_dt_oracle.pdf/png   Delta T_OR against N for S1, S2, S4 (S3 has no oracle)

Usage: python3 metric_scripts/plot_resilience_absolute.py results/paired_analysis_v2_common [--out DIR]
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
SCEN_NAME = {'S1': 'S1: single drone failure', 'S2': 'S2: multi-drone failure',
             'S3': 'S3: multi-panel anomaly', 'S4': 'S4: drone + panel'}
COMPARE = (('centralized', 'Hybrid~\\cite{MarcoPaper}'), ('cbba', 'CBBA'), ('oracle', 'Oracle'))
METHODS = ('centralized', 'cbba', 'decentralized', 'oracle')
SHORT = {'centralized': 'Hyb.', 'cbba': 'CBBA', 'decentralized': 'Auct.', 'oracle': 'Or.'}
FMT = {'rho': '{:.2f}', 'sigma_H': '{:.3f}', 'dT_oracle': '{:.2f}'}
# same hues per method as the paper's other figures (plot_comp_efficiency.py ARCH_RAMPS,
# plot_utilization.py): hybrid teal, auction gold, CBBA purple; oracle dark grey, dashed
STYLE = {
    'centralized': dict(color='#008080', marker='o', label='Hybrid'),
    'cbba': dict(color='#8855b0', marker='^', label='CBBA'),
    'decentralized': dict(color='#c99a00', marker='s', label='Auction (proposed)'),
    'oracle': dict(color='#4a4a4a', marker='D', label='Oracle (bound)'),
}


def t_ci(xs):
    from scipy import stats
    m = statistics.mean(xs)
    if len(xs) < 2:
        return m, 0.0
    return m, stats.t.ppf(0.975, len(xs) - 1) * statistics.stdev(xs) / math.sqrt(len(xs))


def load(d: Path):
    runs = [r for r in csv.DictReader((d / 'runs.csv').open()) if r['method'] in METHODS]
    stats = list(csv.DictReader((d / 'paired_stats.csv').open()))
    vals = defaultdict(list)
    for r in runs:
        for m in METRICS:
            if r.get(m):
                vals[(m, r['scenario'], r['method'], int(r['n']))].append(float(r[m]))
    return vals, stats


def verdict(row, metric):
    p = float(row['p_holm']) if row.get('p_holm') else float('nan')
    if math.isnan(p) or p >= 0.05:
        return 0
    better = (float(row['mean_d']) > 0) == pm.RUN_METRICS[metric].higher_is_better
    return 1 if better else -1


# ---------------------------------------------------------------------------
# Tables
# ---------------------------------------------------------------------------

def _cols():
    return {m: [me for me in METHODS if not (m == 'dT_oracle' and me == 'oracle')]
            for m in METRICS}


def _spans(cols):
    c = 3
    for m in METRICS:
        yield c, c + len(cols[m]) - 1
        c += len(cols[m])


def means_table(vals, stats) -> str:
    sig = {(r['metric'], r['scenario'], int(r['n']), r['other']): verdict(r, r['metric'])
           for r in stats if r['metric'] in METRICS}
    cols = _cols()
    spec = 'cc' + '|'.join('r' * len(cols[m]) for m in METRICS)
    arrow = {True: r'$\uparrow$', False: r'$\downarrow$'}
    head1 = ' & '.join(f'\\multicolumn{{{len(cols[m])}}}{{c}}{{{pm.RUN_METRICS[m].label} '
                       f'{arrow[pm.RUN_METRICS[m].higher_is_better]}}}' for m in METRICS)
    head2 = ' & '.join(SHORT[me] for m in METRICS for me in cols[m])
    lines = [r'\begin{table*}[htbp]', r'\centering', r'\small',
             r'\caption{Primary resilience metrics, mean over the 10 repetitions of each cell '
             r'(9 for CBBA in S2 at $N = 5$); arrows give the direction of improvement. The best '
             r'value among the hybrid, CBBA and the auction is in bold. A mark on a hybrid or CBBA '
             r'value indicates a significant paired difference with the auction (Wilcoxon '
             r'signed-rank, Holm-corrected, $p < 0.05$): $^{*}$ the auction is better, '
             r'$^{\dagger}$ the method is better than the auction. The oracle is a reference '
             r'bound and is not marked; $\Delta T_{\mathrm{OR}}$ is measured against it and is not '
             r'defined in S3.}',
             r'\label{tab:resilience_paired}',
             '\\begin{tabular}{' + spec + '}', r'\toprule',
             ' &  & ' + head1 + r' \\',
             ''.join(f'\\cmidrule(lr){{{a}-{b}}}' for a, b in _spans(cols)),
             'Scen. & $N$ & ' + head2 + r' \\', r'\midrule']
    for sc in SCEN:
        ns = sorted({n for (m, s, me, n) in vals if s == sc})
        for k, n in enumerate(ns):
            cells = []
            for m in METRICS:
                mt = pm.RUN_METRICS[m]
                means = {me: statistics.mean(vals[(m, sc, me, n)]) for me in cols[m]
                         if vals.get((m, sc, me, n))}
                cand = [me for me in ('centralized', 'cbba', 'decentralized') if me in means]
                best = ((max if mt.higher_is_better else min)(cand, key=lambda me: means[me])
                        if cand else None)
                for me in cols[m]:
                    if me not in means:
                        cells.append('---')
                        continue
                    txt = FMT[m].format(means[me])
                    if me == best:
                        txt = f'\\textbf{{{txt}}}'
                    v = sig.get((m, sc, n, me))
                    if me in ('centralized', 'cbba') and v:
                        txt += '$^{*}$' if v == 1 else '$^{\\dagger}$'
                    cells.append(txt)
            first = f'\\multirow{{{len(ns)}}}{{*}}{{{sc}}}' if k == 0 else ''
            lines.append(f'{first} & {n} & ' + ' & '.join(cells) + r' \\')
        lines.append(r'\midrule' if sc != SCEN[-1] else r'\bottomrule')
    lines += [r'\end{tabular}', r'\end{table*}', '']
    return '\n'.join(lines)


def summary_table(stats) -> str:
    lines = [r'\begin{tabular}{l' + 'c' * len(METRICS) + '}', r'\toprule',
             'Auction vs. & ' + ' & '.join(pm.RUN_METRICS[m].label for m in METRICS) + r' \\',
             r'\midrule']
    for other, name in COMPARE:
        cells = []
        for m in METRICS:
            rows = [r for r in stats if r['metric'] == m and r['other'] == other]
            v = [verdict(r, m) for r in rows]
            cells.append(f'{v.count(1)} / {v.count(0)} / {v.count(-1)}' if rows else '---')
        lines.append(f'{name} & ' + ' & '.join(cells) + r' \\')
    lines += [r'\bottomrule', r'\end{tabular}', '']
    return '\n'.join(lines)


# ---------------------------------------------------------------------------
# Figures
# ---------------------------------------------------------------------------

def _setup():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.size': 8.5, 'axes.titlesize': 9, 'axes.labelsize': 9,
                         'legend.fontsize': 8.5, 'axes.linewidth': 0.7,
                         'xtick.major.width': 0.7, 'ytick.major.width': 0.7})
    return plt


def _panel(ax, vals, m, sc, methods):
    """One line per method with a shaded 95 % confidence band."""
    for me in methods:
        ns = sorted(n for (mm, s, mth, n) in vals if mm == m and s == sc and mth == me)
        if not ns:
            continue
        ys, es = zip(*(t_ci(vals[(m, sc, me, n)]) for n in ns))
        st = STYLE[me]
        main = me == 'decentralized'
        if me != 'oracle':
            ax.fill_between(ns, [y - e for y, e in zip(ys, es)], [y + e for y, e in zip(ys, es)],
                            color=st['color'], alpha=0.18 if main else 0.12, lw=0,
                            zorder=2 if main else 1)
        orc = me == 'oracle'
        ax.plot(ns, ys, color=st['color'], marker=st['marker'], ms=5.5 if main or orc else 4.5,
                mfc='white' if orc else st['color'], mec=st['color'], mew=1.3 if orc else 1.0,
                lw=2.2 if main else 1.6 if orc else 1.4, ls=(0, (4, 2)) if orc else '-',
                zorder=4 if main else 3.5 if orc else 3, label=st['label'])
    ax.set_xticks([2, 3, 4, 5])
    ax.set_xlim(1.8, 5.2)
    ax.set_axisbelow(True)
    ax.grid(axis='y', color='#ececec', lw=0.6)
    ax.spines[['top', 'right']].set_visible(False)


def fig_rho_sigma(vals, path: Path):
    plt = _setup()
    fig, axes = plt.subplots(2, 4, figsize=(7.2, 4.0), sharex=True, sharey='row')
    for i, m in enumerate(('rho', 'sigma_H')):
        for j, sc in enumerate(SCEN):
            ax = axes[i][j]
            _panel(ax, vals, m, sc, METHODS)
            if i == 0:
                ax.set_title(SCEN_NAME[sc])
            if j == 0:
                ax.set_ylabel(f'{pm.RUN_METRICS[m].label} (higher is better)')
            if i == 1:
                ax.set_xlabel('Fleet size $N$')
    h, lab = axes[0][0].get_legend_handles_labels()
    fig.legend(h, lab, loc='upper center', ncol=4, frameon=False, bbox_to_anchor=(0.5, 1.0))
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    fig.savefig(path.with_suffix('.pdf'))
    fig.savefig(path.with_suffix('.png'), dpi=220)
    plt.close(fig)


def fig_dt_oracle(vals, path: Path):
    plt = _setup()
    scen = ('S1', 'S2', 'S4')
    fig, axes = plt.subplots(1, 3, figsize=(7.2, 2.3), sharey=True)
    for j, sc in enumerate(scen):
        ax = axes[j]
        ax.axhline(0, color=STYLE['oracle']['color'], lw=1.4, ls=(0, (4, 2)), zorder=2.5)
        _panel(ax, vals, 'dT_oracle', sc, ('centralized', 'cbba', 'decentralized'))
        ax.set_title(SCEN_NAME[sc])
        ax.set_xlabel('Fleet size $N$')
        if j == 0:
            ax.set_ylabel(r'$\Delta T_{\mathrm{OR}}$ (lower is better)')
    h, lab = axes[0].get_legend_handles_labels()
    h.append(plt.Line2D([], [], color=STYLE['oracle']['color'], ls=(0, (4, 2)), lw=1.4))
    lab.append('Oracle makespan')
    fig.legend(h, lab, loc='upper center', ncol=4, frameon=False, bbox_to_anchor=(0.5, 1.02))
    fig.tight_layout(rect=(0, 0, 1, 0.88))
    fig.savefig(path.with_suffix('.pdf'))
    fig.savefig(path.with_suffix('.png'), dpi=220)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('analysis_dir', type=Path)
    ap.add_argument('--out', type=Path, default=None, help='output dir (default: analysis_dir)')
    args = ap.parse_args()
    out = args.out or args.analysis_dir
    out.mkdir(parents=True, exist_ok=True)
    vals, stats = load(args.analysis_dir)
    (out / 'table3_means.tex').write_text(means_table(vals, stats))
    (out / 'table3_summary.tex').write_text(summary_table(stats))
    fig_rho_sigma(vals, out / 'fig_rho_sigma')
    fig_dt_oracle(vals, out / 'fig_dt_oracle')
    print((out / 'table3_means.tex').read_text())


if __name__ == '__main__':
    main()
