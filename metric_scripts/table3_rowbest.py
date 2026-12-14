#!/usr/bin/env python3
"""Re-mark Table 3: in each row the best mean of the three compared methods (hybrid, CBBA,
auction) is bold, and also underlined when the paired tests find that method significantly
better than EACH of the other two (hybrid, CBBA, auction; the
oracle is a reference and is not tested). Pairwise two-sided Wilcoxon on reps sharing the same
schedule, Holm over the 15 cells of each (metric, pair) family, alpha = 0.05.

Usage: table3_rowbest.py --runs runs.csv --tex main-article.tex  (rewrites the tab:resilience_paired rows in place)
"""
import argparse, re
import numpy as np, pandas as pd
from scipy.stats import wilcoxon

CELLS = [(s, n) for s in ('S1', 'S2', 'S3', 'S4') for n in (2, 3, 4, 5) if not (s == 'S2' and n == 2)]
METHODS = ('centralized', 'cbba', 'decentralized')
METRICS = (('rho', True), ('sigma_H', True), ('dT_oracle', False))


def holm(ps):
    ps = np.asarray(ps, float); order = np.argsort(ps); adj = np.empty_like(ps); run = 0.0
    for k, i in enumerate(order):
        run = max(run, min(1.0, (len(ps) - k) * ps[i])); adj[i] = run
    return adj


def family(d, metric, a, b):
    ps, ds = [], []
    for s, n in CELLS:
        x = d[(d.scenario == s) & (d.n == n) & (d.method == a)].set_index('rep')[metric]
        y = d[(d.scenario == s) & (d.n == n) & (d.method == b)].set_index('rep')[metric]
        j = pd.concat([x, y], axis=1, keys=['a', 'b']).dropna()
        df = (j.a - j.b).values
        ps.append(wilcoxon(df).pvalue if len(df) > 1 and np.any(df != 0) else 1.0)
        ds.append(df.mean() if len(df) else 0.0)
    return {c: (p, dm) for c, p, dm in zip(CELLS, holm(ps), ds)}


def winners(d):
    win = {}
    for metric, hib in METRICS:
        fams = {}
        for i, a in enumerate(METHODS):
            for b in METHODS[i + 1:]:
                fams[(a, b)] = family(d, metric, a, b)
        for c in CELLS:
            for m in METHODS:
                ok = True
                for o in METHODS:
                    if o == m:
                        continue
                    key, sgn = ((m, o), 1) if (m, o) in fams else ((o, m), -1)
                    p, dm = fams[key][c]
                    better = (sgn * dm > 0) if hib else (sgn * dm < 0)
                    ok &= p < 0.05 and better
                win[(metric, c, m)] = ok
    return win


def best_marks(d, win):
    """bold: the method with the best mean of hybrid/CBBA/auction in the row; underline: that
    method is significantly better than both others (win[...] from winners())."""
    marks = {}
    for metric, hib in METRICS:
        for c in CELLS:
            sub = d[(d.scenario == c[0]) & (d.n == c[1])]
            mu = {m: sub[sub.method == m][metric].mean() for m in METHODS}
            best = max(mu, key=mu.get) if hib else min(mu, key=mu.get)
            marks[(metric, c, best)] = 'sig' if win[(metric, c, best)] else 'best'
    return marks


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--runs', required=True); ap.add_argument('--tex', required=True)
    a = ap.parse_args()
    d = pd.read_csv(a.runs)
    win = winners(d)
    marks = best_marks(d, win)
    s = open(a.tex).read()
    i = s.index(r'\label{tab:resilience_paired}'); i = s.index(r'\midrule', i); j = s.index(r'\bottomrule', i)
    body = s[i:j]; out = []; sc = None
    for line in body.split('\n'):
        m = re.match(r'\s*(?:\\multirow\{\d\}\{\*\}\{(S\d)\})?\s*&\s*(\d)\s*&(.*)\\\\', line)
        if not m:
            out.append(line); continue
        sc = m.group(1) or sc; n = int(m.group(2))
        vals = [v.strip() for v in m.group(3).split('&')]
        for _ in range(4):
            vals = [re.sub(r'\\(?:textbf|underline)\{(.*)\}$', r'\1', v) for v in vals]
        # columns: rho Hyb CBBA Auct Or | sigma Hyb CBBA Auct Or | dT Hyb CBBA Auct
        cols = [('rho', 0), ('rho', 1), ('rho', 2), None, ('sigma_H', 0), ('sigma_H', 1), ('sigma_H', 2), None,
                ('dT_oracle', 0), ('dT_oracle', 1), ('dT_oracle', 2)]
        for k, cm in enumerate(cols):
            if cm:
                mk = marks.get((cm[0], (sc, n), METHODS[cm[1]]))
                if mk == 'best':
                    vals[k] = r'\textbf{%s}' % vals[k]
                elif mk == 'sig':
                    vals[k] = r'\underline{\textbf{%s}}' % vals[k]
        head = line.split('&')[0]
        out.append(head + '& ' + str(n) + ' & ' + ' & '.join(vals) + r' \\')
    s = s[:i] + '\n'.join(out) + s[j:]
    open(a.tex, 'w').write(s)
    for k, v in sorted(marks.items()):
        print(k, v)


if __name__ == '__main__':
    main()
