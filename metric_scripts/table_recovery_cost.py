#!/usr/bin/env python3
"""Compact recovery-cost table (replaces the paired latency and communication tables).

Rows: fleet size N. Columns: mean per method of
  T_alloc  (s)    pooled over the drone-failure scenarios S1, S2, S4
  T_reinsp (s)    S3 (panel anomaly only)
  kappa    (B/wp) pooled over S1, S2, S4
Marks follow Table 3: the best of hybrid/CBBA/auction in each row is bold, and underlined when it is
significantly better than each of the other two. Paired by (scenario, rep); two-sided Wilcoxon;
Holm over the N cells of each metric x pair of methods.
The oracle is shown for T_alloc and T_reinsp and never tested.
kappa uses a COMMON denominator: for every method, the recovery bytes of each failure are divided
by the waypoints the failed drone had left at injection in the AUCTION run of the same scenario and
rep (same seeded failure schedule), read from results/paired_analysis/react_breakdown.csv. Each
method's own split would otherwise change the denominator (the hybrid's unbalanced split leaves the
failed drone 0-4 waypoints in some reps, which inflates its kappa or makes it undefined).

Usage: table_recovery_cost.py --runs results/paired_analysis_v2_common/runs.csv --out DIR
"""
import argparse
from pathlib import Path

import numpy as np
import pandas as pd
from scipy.stats import wilcoxon

NS = (2, 3, 4, 5)
METRICS = [  # key, scenarios, label, methods shown, format
    ('t_alloc', ('S1', 'S2', 'S4'), r'$T_{\mathrm{alloc}}$ (s) $\downarrow$',
     ('centralized', 'cbba', 'decentralized', 'oracle'), '{:.3f}'),
    ('t_reinsp', ('S3',), r'$T_{\mathrm{reinsp}}$ (s) $\downarrow$',
     ('centralized', 'cbba', 'decentralized', 'oracle'), '{:.1f}'),
    ('kappa', ('S1', 'S2', 'S4'), r'$\kappa$ (B/wp) $\downarrow$',
     ('centralized', 'cbba', 'decentralized'), '{:,.0f}'),
]
SHORT = {'centralized': 'Hyb.', 'cbba': 'CBBA', 'decentralized': 'Auct.', 'oracle': 'Or.'}


def holm(ps):
    ps = np.asarray(ps, float)
    order = np.argsort(ps)
    adj = np.empty_like(ps)
    run = 0.0
    for k, i in enumerate(order):
        run = max(run, min(1.0, (len(ps) - k) * ps[i]))
        adj[i] = run
    return adj


COMPARED = ('centralized', 'cbba', 'decentralized')


def analyse(d):
    """means per (metric, method, N); sig[(metric, a, b, N)] = (p_holm, mean(a - b)) for every
    pair of compared methods, Holm over the 4 N cells of each (metric, pair) family."""
    means, sig = {}, {}
    for key, scs, _, methods, _ in METRICS:
        sub = d[d.scenario.isin(scs)]
        for m in methods:
            for n in NS:
                v = sub[(sub.method == m) & (sub.n == n)][key].dropna()
                means[(key, m, n)] = v.mean() if len(v) else np.nan
        for ia, ma in enumerate(COMPARED):
            for mb in COMPARED[ia + 1:]:
                ps, ds = [], []
                for n in NS:
                    a = sub[(sub.method == ma) & (sub.n == n)].set_index(['scenario', 'rep'])[key]
                    b = sub[(sub.method == mb) & (sub.n == n)].set_index(['scenario', 'rep'])[key]
                    j = pd.concat([a, b], axis=1, keys=['a', 'b']).dropna()
                    diff = (j.a - j.b).values
                    ds.append(diff.mean())
                    ps.append(wilcoxon(diff).pvalue if len(diff) > 1 and np.any(diff != 0) else 1.0)
                for n, p, dm in zip(NS, holm(ps), ds):
                    sig[(key, ma, mb, n)] = (p, dm)
                    sig[(key, mb, ma, n)] = (p, -dm)
    return means, sig


def mark(means, sig, key, n):
    """(best method, significant?) among the compared methods; every metric is lower-is-better."""
    best = min(COMPARED, key=lambda m: means[(key, m, n)])
    ok = all(sig[(key, best, o, n)][0] < 0.05 and sig[(key, best, o, n)][1] < 0
             for o in COMPARED if o != best)
    return best, ok


def table(means, sig):
    cols = sum(len(m[3]) for m in METRICS)
    spec = 'c' + '|'.join('r' * len(m[3]) for m in METRICS)
    head1 = ' & '.join(r'\multicolumn{%d}{c%s}{%s}' % (len(m[3]), '|' if i < len(METRICS) - 1 else '', m[2])
                       for i, m in enumerate(METRICS))
    head2 = ' & '.join(SHORT[x] for m in METRICS for x in m[3])
    rules = []
    c0 = 2
    for m in METRICS:
        rules.append(r'\cmidrule(lr){%d-%d}' % (c0, c0 + len(m[3]) - 1))
        c0 += len(m[3])
    L = [r'\begin{table}[htbp]', r'\centering', r'\small',
         r'\caption{Recovery cost per fleet size: mean of each method. $T_{\mathrm{alloc}}$ and '
         r'$\kappa$ are pooled over the drone-failure scenarios (S1, S2, S4), on which they do not '
         r'depend (up to 30 paired repetitions per cell, 20 at $N = 2$, where S2 is not run); '
         r'$T_{\mathrm{reinsp}}$ is from the panel-anomaly scenario S3. \begin{PROTO}As in '
         r'Table~\ref{tab:resilience_paired}, the best value of the three compared methods is in '
         r'bold, and also underlined when the paired tests of Section~\ref{sec:stats} find that '
         r'method significantly better than each of the other two.\end{PROTO} The oracle is a reference and is not tested; it '
         r'exchanges no inter-drone messages and has no $\kappa$.}',
         r'\label{tab:recovery_cost}',
         r'\setlength{\tabcolsep}{3.5pt}',
         r'\begin{tabular}{%s}' % spec, r'\toprule',
         r' & ' + head1 + r' \\', ''.join(rules),
         r'$N$ & ' + head2 + r' \\', r'\midrule']
    for n in NS:
        cells = []
        for key, _, _, methods, fmt in METRICS:
            for m in methods:
                v = means[(key, m, n)]
                s = '---' if np.isnan(v) else fmt.format(v).replace(',', r'\,')
                best, ok = mark(means, sig, key, n)
                if m == best:
                    s = r'\underline{\textbf{%s}}' % s if ok else r'\textbf{%s}' % s
                cells.append(s)
        L.append(f'{n} & ' + ' & '.join(cells) + r' \\')
    L += [r'\bottomrule', r'\end{tabular}', r'\end{table}']
    return '\n'.join(L) + '\n'


def common_kappa(d, breakdown):
    """Replace d.kappa with sum(k_bytes) / sum(auction m_lost) over each run's failures."""
    r = pd.read_csv(breakdown)
    r = r[r.scenario.isin(['S1', 'S2', 'S4']) & r.method.isin(COMPARED)]
    den = (r[r.method == 'decentralized'].set_index(['scenario', 'n', 'rep', 'failed'])
           .m_lost.rename('m_common'))
    r = r.join(den, on=['scenario', 'n', 'rep', 'failed']).dropna(subset=['m_common', 'k_bytes'])
    g = r.groupby(['method', 'scenario', 'n', 'rep']).agg(b=('k_bytes', 'sum'), m=('m_common', 'sum'))
    g = (g.b / g.m).rename('kappa').reset_index()
    d = d.drop(columns='kappa').merge(g, on=['method', 'scenario', 'n', 'rep'], how='left')
    return d


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--runs', type=Path, default=Path('results/paired_analysis_v2_common/runs.csv'))
    ap.add_argument('--out', type=Path, default=Path('results/paired_analysis_v2_common'))
    ap.add_argument('--breakdown', type=Path,
                    default=Path('results/paired_analysis/react_breakdown.csv'))
    a = ap.parse_args()
    d = common_kappa(pd.read_csv(a.runs), a.breakdown)
    means, sig = analyse(d)
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / 'table_recovery_cost.tex').write_text(table(means, sig))
    print((a.out / 'table_recovery_cost.tex').read_text())
    for k, v in sorted(sig.items()):
        print(k, f'p_holm={v[0]:.4f} d={v[1]:+.3f}')


if __name__ == '__main__':
    main()
