#!/usr/bin/env python3
"""paired_analysis.py -- paired statistics for the seeded IC-DCPP campaigns.

Every method of a campaign reads the same seeded failure schedule, so rep r of
each method sees the same failing drone(s), progress and panels.  Per cell
(scenario, N) the runs are paired by rep, and for each metric x and each other
method o the per-rep differences

    d_r = x_r^{ref} - x_r^{o}           (ref = auction, `decentralized`)

are summarized by their mean, a 95 % t interval, and a Wilcoxon signed-rank
test; p-values are Holm-corrected across the cells of each (metric, o)
family.  Rep-level metrics (paired_metrics.REP_METRICS, e.g. the fraction of
the oracle - no-recovery gap closed) are summarized per cell the same way.

Outputs (in --out, default results/paired_analysis/):
  runs.csv             one row per usable run, every metric
  pairs.csv            one row per (cell, metric, o, rep): d_r
  paired_stats.csv     one row per (cell, metric, o): n, mean, CI, p, p_holm
  rep_stats.csv        one row per (cell, rep metric): n, mean, CI, median
  table3_paired.tex    Delta [95 % CI] with Holm significance, ref vs each o, for the
                       resilience metrics (rho, sigma_H, Delta T_OR)
  table3_absolute.tex  the same metrics, mean +- sd per method (with n)
  table_latency.tex, table_secondary_paired.tex, table_comm.tex, table_safety.tex
                       the same paired table for latencies (T_alloc, T_reinsp, S3's
                       Delta T_nom), sigma / eta / R, communication (kappa), and separation /
                       lock cost (path-lock ablation)
  delta_ci.pdf / .png  Delta with CI per N, one row per scenario
  data_quality.md      failed / odd runs, schedule mismatches, missing pairs,
                       baselines used

Incremental: the per-run bag pass is cached by paired_runs.py, so re-running
after more runs finish only reads the new bags.  Run inside the container:

    docker exec emlanding bash -ic 'cd ~/projects/project_coresense && \\
        python3 metric_scripts/paired_analysis.py results/campaign_S*'
"""

__authors__ = 'Guillermo GP-Lenza'
__license__ = 'BSD-3-Clause'

import argparse
import csv
import hashlib
import importlib.util
import json
import math
import statistics
import sys
from collections import defaultdict
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Callable, Dict, List, Optional

import yaml

SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_DIR = SCRIPT_DIR.parent
sys.path.insert(0, str(SCRIPT_DIR))

import paired_metrics as pm  # noqa: E402
from paired_runs import collect  # noqa: E402

METHOD_LABELS = {
    'decentralized': 'Auction',
    'centralized': 'Hybrid',
    'cbba': 'CBBA',
    'oracle': 'Oracle',
    'norecovery': 'No recovery',
    'nolock': 'No lock',
}
# without failures these behave like the auction, so they share its nominal
BASELINE_ALIAS = {'oracle': 'decentralized', 'norecovery': 'decentralized'}
# legacy utilization_curves_all.json mode names
LEGACY_MODES = {'centralized': 'centralized_powell', 'decentralized': 'decentralized',
                'cbba': 'decentralized_cbba', 'nolock': 'decentralized'}
DEFAULT_LEGACY = PROJECT_DIR / 'utilization_curves_all.json'
DEFAULT_OUT = PROJECT_DIR / 'results' / 'paired_analysis'


# ---------------------------------------------------------------------------
# Nominal baselines (rho, sigma)
# ---------------------------------------------------------------------------

def mission_fingerprint(stem: str) -> Optional[str]:
    """Hash of a mission's coverage layers: S1-S4 share the mission for a given N,
    so a nominal run is a valid baseline only when this matches."""
    f = next(iter((PROJECT_DIR / 'missions').rglob(f'{stem}.yaml')), None)
    if f is None:
        return None
    layers = yaml.safe_load(f.read_text()).get('layers')
    return hashlib.md5(json.dumps(layers, sort_keys=True).encode()).hexdigest()[:10]


class Baselines:
    """Nominal (no-failure) makespan and AUC per (mission fingerprint, method).

    Sources, best first: runs with no scheduled events in --baseline campaigns
    whose mission matches (fingerprint); else the legacy no-failure curves of
    utilization_curves_all.json for the same N, flagged as mismatched when its
    waypoint count differs.  scope='common' uses the reference method's nominal
    for every method (so rho differences reduce to makespan differences)."""

    def __init__(self, records: List[dict], legacy: Optional[Path], scope: str, ref: str,
                 sigma_hold: bool):
        self.scope, self.ref, self.hold = scope, ref, sigma_hold
        self.used: Dict[tuple, dict] = {}
        self._fp_cache: Dict[str, Optional[str]] = {}
        groups: Dict[tuple, List[dict]] = defaultdict(list)
        for r in records:
            if r.get('bag') and r['bag'].get('steps') and not r['failure'] and not r['reinspect']:
                groups[(self.fp(r['mission']), r['method'])].append(
                    {'makespan': r['metrics']['makespan'], 'steps': r['bag']['steps'],
                     'n_wps': r['bag']['n_wps']})
        self.own = {k: self._summarize(v, f'campaign ({len(v)} runs)') for k, v in groups.items()}
        self.legacy: Dict[tuple, dict] = {}
        if legacy and legacy.exists():
            lg: Dict[tuple, List[dict]] = defaultdict(list)
            for c in json.loads(legacy.read_text()):
                if c.get('group') == 'run_0_failures':
                    lg[(c['count'], c['mode'])].append(
                        {'makespan': c['steps'][-1][0], 'steps': c['steps'], 'n_wps': c['n_wps']})
            self.legacy = {k: self._summarize(v, f'legacy run_0_failures ({len(v)} runs)')
                           for k, v in lg.items()}

    def fp(self, stem: str) -> Optional[str]:
        if stem not in self._fp_cache:
            self._fp_cache[stem] = mission_fingerprint(stem)
        return self._fp_cache[stem]

    def _summarize(self, runs: List[dict], source: str) -> dict:
        t_nom = statistics.mean(x['makespan'] for x in runs)
        auc = statistics.mean(pm.auc_at(x['steps'], t_nom, self.hold) for x in runs)
        return {'makespan': t_nom, 'auc': auc, 'n': len(runs), 'source': source,
                'n_wps': sorted({x['n_wps'] for x in runs})}

    def __call__(self, rec: dict, common: bool = False,
                 method: Optional[str] = None) -> Optional[dict]:
        """Nominal for rec; `method` asks for that method's own nominal."""
        method = method or (self.ref if (common or self.scope == 'common') else rec['method'])
        method = BASELINE_ALIAS.get(method, method)
        key = (rec['scenario'], rec['n'], rec['method'] if method == rec['method']
               or BASELINE_ALIAS.get(rec['method']) == method else f'{rec["method"]}->{method}')
        b = self.own.get((self.fp(rec['mission']), method))
        if b is None:
            lb = self.legacy.get((rec['n'], LEGACY_MODES.get(method, method)))
            if lb is not None:
                b = dict(lb)
                run_wps = (rec.get('bag') or {}).get('n_wps')
                if run_wps is not None and run_wps not in lb['n_wps']:
                    b['source'] += f' MISMATCH: {lb["n_wps"]} wps vs run {run_wps}'
        if b is not None:
            self.used.setdefault(key, dict(b, method=method))
        return b


@dataclass
class Ctx:
    baseline: Callable
    discount_oracle: bool = True
    sigma_hold: bool = True
    # filled by analyse(): (scenario, n) -> method -> rep -> record, and H_r
    cells: Dict[tuple, Dict[str, Dict[int, dict]]] = field(default_factory=dict)
    horizons: Dict[tuple, float] = field(default_factory=dict)
    # (scenario, n, rep) -> latest end (adjusted makespan) of any method, no-recovery included
    rep_ends: Dict[tuple, float] = field(default_factory=dict)

    def common(self) -> 'Ctx':
        """Same context with the reference method's nominal for every run."""
        return replace(self, baseline=lambda rec, **kw: self.baseline(rec, common=True))

    def peer(self, rec: dict, method: str) -> Optional[dict]:
        """The run of `method` in the same (scenario, N, rep), if its events match."""
        other = self.cells.get((rec['scenario'], rec['n']), {}).get(method, {}).get(rec['rep'])
        if other is None or schedule_key(other) != schedule_key(rec):
            return None
        return other

    def rep_end(self, rec: dict) -> Optional[float]:
        return self.rep_ends.get((rec['scenario'], rec['n'], rec['rep']))

    def horizon(self, rec: dict) -> Optional[float]:
        return self.horizons.get((rec['scenario'], rec['n'], rec['rep']))


# ---------------------------------------------------------------------------
# Statistics
# ---------------------------------------------------------------------------

def t_ci(xs: List[float], level: float = 0.95) -> tuple:
    from scipy import stats
    n = len(xs)
    m = statistics.mean(xs)
    if n < 2:
        return m, float('nan'), float('nan'), float('nan')
    sd = statistics.stdev(xs)
    h = stats.t.ppf(0.5 + level / 2, n - 1) * sd / math.sqrt(n)
    return m, sd, m - h, m + h


def wilcoxon_p(ds: List[float]) -> float:
    from scipy import stats
    nz = [d for d in ds if abs(d) > 1e-12]
    if len(nz) == 0:
        return 1.0
    try:
        return float(stats.wilcoxon(ds, zero_method='wilcox').pvalue)
    except ValueError:
        return float('nan')


def ttest_p(ds: List[float]) -> float:
    """Paired t-test p (one-sample t on d_r), reported next to Wilcoxon."""
    from scipy import stats
    if len(ds) < 2 or statistics.pstdev(ds) == 0:
        return 1.0 if all(abs(d) < 1e-12 for d in ds) else float('nan')
    return float(stats.ttest_1samp(ds, 0.0).pvalue)


def holm(ps: List[float]) -> List[float]:
    """Holm step-down adjusted p-values (NaN entries are left out and kept NaN)."""
    idx = sorted((p, i) for i, p in enumerate(ps) if not math.isnan(p))
    m, out, running = len(idx), [float('nan')] * len(ps), 0.0
    for k, (p, i) in enumerate(idx):
        running = max(running, min(1.0, (m - k) * p))
        out[i] = running
    return out


def stars(p: float) -> str:
    if math.isnan(p):
        return ''
    return '***' if p < 1e-3 else '**' if p < 1e-2 else '*' if p < 0.05 else ''


# ---------------------------------------------------------------------------
# Pipeline
# ---------------------------------------------------------------------------

def schedule_key(rec: dict) -> str:
    f = sorted((x.get('drone'), round(float(x.get('at_progress', -1)), 3)) for x in rec['failure'])
    p = sorted((x.get('waypoint'), round(float(x.get('at_progress', -1)), 3))
               for x in rec['reinspect'])
    return json.dumps([f, p])


def usable(rec: dict) -> Optional[str]:
    """None when the run can be analysed, else the reason it cannot."""
    if rec.get('state') not in (None, 'done'):
        return f'state={rec.get("state")}' + (f' ({rec["error"]})' if rec.get('error') else '')
    if not rec['files'].get('metrics'):
        return 'no metrics.yaml (discarded or unfinished)'
    if rec.get('bag_error'):
        return f'bag unreadable: {rec["bag_error"]}'
    if not rec.get('bag'):
        return 'no bag curve'
    fired = rec['bag'].get('fail_times')
    if fired is not None and len(fired) < len(rec.get('failure') or []):
        # e.g. S2 no-recovery: the injector waits for a recovery EXECUTE before the
        # second failure, which no-recovery never sends, so the run does not match
        # its schedule and cannot be paired
        return (f'{len(rec["failure"])} failures scheduled, only {len(fired)} injected '
                '(the run does not follow its schedule)')
    return None


def analyse(records: List[dict], ctx: Ctx, ref: str, others: Optional[List[str]],
            metrics: List[str], holm_family: str = 'metric', outlier_rel: float = 0.05) -> dict:
    issues: List[dict] = []
    # -- usable runs, one per (cell, method, rep) ---------------------------------
    cells: Dict[tuple, Dict[str, Dict[int, dict]]] = defaultdict(lambda: defaultdict(dict))
    for r in records:
        why = usable(r)
        if why:
            if r.get('state') != 'queued' and r.get('state') != 'running':
                issues.append({'kind': 'unusable', 'run': r['run'], 'detail': why})
            continue
        if r['scenario'] == 'S0' or (not r['failure'] and not r['reinspect']):
            continue  # nominal runs feed the baselines only
        slot = cells[(r['scenario'], r['n'])][r['method']]
        if r['rep'] in slot:
            issues.append({'kind': 'duplicate', 'run': r['run'],
                           'detail': f'also {slot[r["rep"]]["run"]}; keeping the later attempt'})
            if (r.get('attempt') or 0) < (slot[r['rep']].get('attempt') or 0):
                continue
        slot[r['rep']] = r

    # -- same-rep context: peers and the common post-failure horizon -------------
    ctx.cells = cells
    for cell, by_method in cells.items():
        for method, reps in by_method.items():
            for rep, r in reps.items():
                t = pm.adjusted_makespan(r, ctx)
                if t is not None:
                    key = cell + (rep,)
                    ctx.rep_ends[key] = max(ctx.rep_ends.get(key, t), t)
            if method == 'norecovery':
                continue
            for rep, r in reps.items():
                w = pm.post_failure_window(r, ctx)
                if w is not None:
                    key = cell + (rep,)
                    ctx.horizons[key] = max(ctx.horizons.get(key, w), w)

    # -- per-run metric values -----------------------------------------------------
    values: Dict[tuple, Dict[str, float]] = {}
    run_rows = []
    for cell, by_method in cells.items():
        for method, reps in by_method.items():
            for rep, r in reps.items():
                row = {'scenario': cell[0], 'n': cell[1], 'method': method, 'rep': rep,
                       'run': r['run'], 'campaign': r['campaign']}
                for name in metrics:
                    mt = pm.RUN_METRICS[name]
                    v = mt.fn(r, ctx) if mt.applies(cell[0], method) else None
                    row[name] = v
                    values[(cell, method, rep, name)] = v
                run_rows.append(row)

    # -- odd runs (robust z on makespan within cell x method) ----------------------
    for cell, by_method in cells.items():
        for method, reps in by_method.items():
            ms = {rep: r['metrics'].get('makespan') for rep, r in reps.items()}
            xs = [v for v in ms.values() if v is not None]
            if len(xs) >= 4:
                med = statistics.median(xs)
                mad = statistics.median(abs(x - med) for x in xs) or 1e-9
                for rep, v in ms.items():
                    z = 0.6745 * (v - med) / mad
                    if abs(z) > 3.5 and abs(v - med) > outlier_rel * med:
                        issues.append({'kind': 'outlier', 'run': reps[rep]['run'],
                                       'detail': f'makespan {v:.1f} s, robust z = {z:+.1f} '
                                                 f'(cell median {med:.1f} s)'})
            for rep, r in reps.items():
                steps = (r.get('bag') or {}).get('steps')
                cov = steps[-1][1] if steps else r['metrics'].get('utilization')
                if cov is not None and cov < 0.999 and method != 'norecovery':
                    issues.append({'kind': 'incomplete', 'run': r['run'],
                                   'detail': f'coverage {cov:.3f}'})
                if method in ('decentralized', 'cbba', 'oracle', 'nolock', 'norecovery') \
                        and r['metrics'].get('msgs_auction', 1) == 0 \
                        and r['metrics'].get('msgs_lock', 1) == 0:
                    issues.append({'kind': 'comm', 'run': r['run'],
                                   'detail': 'auction mode with zero gateway messages'})
                if method == 'oracle' and r['failure'] and not r['bag'].get('oracle_solves'):
                    issues.append({'kind': 'oracle', 'run': r['run'],
                                   'detail': 'no `oracle solveTime` fact: solve time not discounted'})
                if r['failure'] and r['bag'].get('t_fail') is None:
                    issues.append({'kind': 'event', 'run': r['run'],
                                   'detail': 'failure scheduled but no failure marker in the bag '
                                             '(loss_R, eta undefined)'})
                for e in r['bag'].get('reinspections', []):
                    if e.get('excluded'):
                        issues.append({'kind': 'reinspect_excluded', 'run': r['run'],
                                       'detail': f'{e.get("waypoint")}: anomaly at '
                                                 f'{e.get("t_anomaly")} s, {e["excluded"]}'})
                    elif e.get('delay') is None:
                        issues.append({'kind': 'reinspect', 'run': r['run'],
                                       'detail': f'{e.get("waypoint")}: anomaly at '
                                                 f'{e.get("t_anomaly")} s, re-visit not found'})
                h = pm.sigma_h_horizon(r, ctx)
                t_end = pm.adjusted_makespan(r, ctx)
                if h and t_end and t_end > h and method != 'norecovery':
                    issues.append({'kind': 'horizon', 'run': r['run'],
                                   'detail': f'ends at {t_end:.1f} s, after the sigma_H horizon '
                                             f'{h:.1f} s (coverage past H not counted)'})
                nf = len(r['bag'].get('kb_failures') or [])
                if method != 'centralized' and nf < len(r['failure']):
                    issues.append({'kind': 'event', 'run': r['run'],
                                   'detail': f'{len(r["failure"])} failure(s) scheduled, '
                                             f'{nf} droneStatus failed fact(s) in the bag'})

    # -- pairing ----------------------------------------------------------------------
    pair_rows, stat_rows, missing = [], [], []
    for cell in sorted(cells):
        by_method = cells[cell]
        if ref not in by_method:
            missing.append({'cell': cell, 'method': ref, 'reps': 'all (reference absent)'})
            continue
        for o in sorted(by_method):
            if o == ref or (others and o not in others):
                continue
            ra, ro = by_method[ref], by_method[o]
            only_a, only_o = sorted(set(ra) - set(ro)), sorted(set(ro) - set(ra))
            if only_a or only_o:
                missing.append({'cell': cell, 'method': o,
                                'reps': f'{METHOD_LABELS.get(ref, ref)} only: {only_a}; '
                                        f'{METHOD_LABELS.get(o, o)} only: {only_o}'})
            common = []
            for rep in sorted(set(ra) & set(ro)):
                if schedule_key(ra[rep]) != schedule_key(ro[rep]):
                    issues.append({'kind': 'schedule', 'run': ro[rep]['run'],
                                   'detail': f'events differ from {ra[rep]["run"]}: pair dropped'})
                else:
                    common.append(rep)
            for name in metrics:
                mt = pm.RUN_METRICS[name]
                if not mt.applies(cell[0]):
                    continue
                ds, xa, xo = [], [], []
                for rep in common:
                    a, b = values[(cell, ref, rep, name)], values[(cell, o, rep, name)]
                    if a is None or b is None:
                        continue
                    ds.append(a - b)
                    xa.append(a)
                    xo.append(b)
                    pair_rows.append({'scenario': cell[0], 'n': cell[1], 'metric': name,
                                      'ref': ref, 'other': o, 'rep': rep,
                                      'x_ref': a, 'x_other': b, 'd': a - b})
                if not ds:
                    continue
                m, sd, lo, hi = t_ci(ds)
                stat_rows.append({'scenario': cell[0], 'n': cell[1], 'metric': name,
                                  'ref': ref, 'other': o, 'n_pairs': len(ds),
                                  'mean_ref': statistics.mean(xa), 'mean_other': statistics.mean(xo),
                                  'sd_ref': statistics.stdev(xa) if len(xa) > 1 else float('nan'),
                                  'sd_other': statistics.stdev(xo) if len(xo) > 1 else float('nan'),
                                  'mean_d': m, 'sd_d': sd, 'ci_lo': lo, 'ci_hi': hi,
                                  'wins_ref': sum(1 for d in ds if (d > 0) == mt.higher_is_better
                                                  and abs(d) > 1e-12),
                                  'p_wilcoxon': wilcoxon_p(ds), 'p_ttest': ttest_p(ds)})
    # Holm across cells, one family per (metric, other)
    # family: every cell of one (metric, other) pair, or of one scenario too
    fam: Dict[tuple, List[int]] = defaultdict(list)
    for i, s in enumerate(stat_rows):
        key = (s['metric'], s['other']) + ((s['scenario'],) if holm_family == 'scenario' else ())
        fam[key].append(i)
    for idxs in fam.values():
        for i, p in zip(idxs, holm([stat_rows[i]['p_wilcoxon'] for i in idxs])):
            stat_rows[i]['p_holm'] = p
            stat_rows[i]['family_size'] = len(idxs)

    # -- rep-level metrics --------------------------------------------------------------
    rep_rows = []
    for cell in sorted(cells):
        by_method = cells[cell]
        for name, mt in pm.REP_METRICS.items():
            if not mt.applies(cell[0]) or any(m not in by_method for m in mt.needs):
                continue
            reps = set.intersection(*(set(by_method[m]) for m in mt.needs))
            vals = []
            for rep in sorted(reps):
                group = {m: by_method[m][rep] for m in mt.needs}
                if len({schedule_key(g) for g in group.values()}) != 1:
                    continue
                v = mt.fn(group, ctx)
                if v is not None:
                    vals.append(v)
            if vals:
                m, sd, lo, hi = t_ci(vals)
                rep_rows.append({'scenario': cell[0], 'n': cell[1], 'metric': name,
                                 'n_reps': len(vals), 'mean': m, 'sd': sd, 'ci_lo': lo,
                                 'ci_hi': hi, 'median': statistics.median(vals)})

    return {'cells': cells, 'run_rows': run_rows, 'pair_rows': pair_rows,
            'stat_rows': stat_rows, 'rep_rows': rep_rows, 'issues': issues,
            'missing': missing}


# ---------------------------------------------------------------------------
# Outputs
# ---------------------------------------------------------------------------

def write_csv(path: Path, rows: List[dict]) -> None:
    if not rows:
        path.write_text('')
        return
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with path.open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)


def _num(v: float, fmt: str, sign: bool = False) -> str:
    if v is None or (isinstance(v, float) and math.isnan(v)):
        return '--'
    s = fmt.format(v)
    if sign and v >= 0:
        s = '+' + s
    return s


def latex_paired(stat_rows: List[dict], metrics: List[str], ref: str, caption: str,
                 label: str) -> str:
    stat_rows = [s for s in stat_rows if s['metric'] in metrics]
    if not stat_rows:
        return f'% {label}: no paired data yet for {", ".join(metrics)}\n'
    """Rows: N x comparison x metric; columns: scenarios. Cell: Delta [lo, hi] + stars.
    Bold when Holm-significant in the ref's favor, a dagger when against it."""
    scen = sorted({s['scenario'] for s in stat_rows})
    ns = sorted({s['n'] for s in stat_rows})
    others = [o for o in METHOD_LABELS if o != ref and any(s['other'] == o for s in stat_rows)]
    idx = {(s['scenario'], s['n'], s['metric'], s['other']): s for s in stat_rows}
    rl = METHOD_LABELS.get(ref, ref)
    n_max = max((s['n_pairs'] for s in stat_rows), default=0)
    caption += rf' $n={n_max}$ pairs per cell unless given as a subscript.'
    out = [r'\begin{table*}[htbp]', r'\centering', r'\small',
           rf'\caption{{{caption}}}', rf'\label{{{label}}}',
           r'\begin{tabular}{cll' + 'c' * len(scen) + '}', r'\toprule',
           r'$N$ & Comparison & & ' + ' & '.join(scen) + r' \\', r'\midrule']
    for n in ns:
        rows = [(o, m) for o in others for m in metrics
                if any((sc, n, m, o) in idx for sc in scen)]
        for i, (o, m) in enumerate(rows):
            mt = pm.RUN_METRICS[m]
            first = (f'\\multirow{{{len(rows)}}}{{*}}{{{n}}}' if i == 0 else '')
            comp = (f'{rl} $-$ {METHOD_LABELS.get(o, o)}'
                    if i == 0 or rows[i - 1][0] != o else '')
            cells = []
            for sc in scen:
                s = idx.get((sc, n, m, o))
                if s is None:
                    cells.append('---')
                    continue
                txt = (f'{_num(s["mean_d"], mt.fmt, True)}\\,'
                       f'[{_num(s["ci_lo"], mt.fmt)}, {_num(s["ci_hi"], mt.fmt)}]')
                p = s.get('p_holm', float('nan'))
                sig = stars(p)
                favours_ref = (s['mean_d'] > 0) == mt.higher_is_better
                if sig and favours_ref:
                    txt = rf'\mathbf{{{txt}}}^{{{sig}}}'
                elif sig:
                    txt = rf'{txt}^{{\dagger{sig}}}'
                if s['n_pairs'] < n_max:
                    txt += rf'_{{({s["n_pairs"]})}}'
                cells.append(f'${txt}$')
            unit = f' ({mt.unit})' if mt.unit else ''
            out.append(f'  {first} & {comp} & {mt.label}{unit} & ' + ' & '.join(cells) + r' \\')
        out.append(r'\midrule' if n != ns[-1] else r'\bottomrule')
    out += [r'\end{tabular}', r'\end{table*}', '']
    return '\n'.join(out)


def latex_absolute(run_rows: List[dict], metrics: List[str], caption: str, label: str) -> str:
    scen = sorted({r['scenario'] for r in run_rows})
    ns = sorted({r['n'] for r in run_rows})
    methods = [m for m in METHOD_LABELS if any(r['method'] == m for r in run_rows)]
    vals: Dict[tuple, List[float]] = defaultdict(list)
    for r in run_rows:
        for m in metrics:
            if r.get(m) is not None:
                vals[(r['scenario'], r['n'], r['method'], m)].append(r[m])
    out = [r'\begin{table*}[htbp]', r'\centering', r'\small',
           rf'\caption{{{caption}}}', rf'\label{{{label}}}',
           r'\begin{tabular}{cll' + 'c' * len(scen) + '}', r'\toprule',
           r'$N$ & Method & & ' + ' & '.join(scen) + r' \\', r'\midrule']
    for n in ns:
        rows = [(me, m) for me in methods for m in metrics
                if any(vals.get((sc, n, me, m)) for sc in scen)]
        for i, (me, m) in enumerate(rows):
            mt = pm.RUN_METRICS[m]
            first = f'\\multirow{{{len(rows)}}}{{*}}{{{n}}}' if i == 0 else ''
            name = METHOD_LABELS.get(me, me) if i == 0 or rows[i - 1][0] != me else ''
            cells = []
            for sc in scen:
                xs = vals.get((sc, n, me, m))
                if not xs:
                    cells.append('---')
                    continue
                sd = statistics.stdev(xs) if len(xs) > 1 else float('nan')
                cells.append(f'${_num(statistics.mean(xs), mt.fmt)}\\pm{_num(sd, mt.fmt)}$'
                             f'\\,{{\\scriptsize({len(xs)})}}')
            out.append(f'  {first} & {name} & {mt.label} & ' + ' & '.join(cells) + r' \\')
        out.append(r'\midrule' if n != ns[-1] else r'\bottomrule')
    out += [r'\end{tabular}', r'\end{table*}', '']
    return '\n'.join(out)


# categorical slots 1-4 of the dataviz reference palette (light), fixed per method
_COLORS = {'centralized': '#2a78d6', 'cbba': '#eb6834', 'oracle': '#1baf7a',
           'norecovery': '#eda100', 'nolock': '#e87ba4'}
# comparisons that differ by orders of magnitude get a symlog axis
_LOG_METRICS = ('kappa', 'k_bytes', 'msgs', 'kbytes')
_MARKERS = {'centralized': 'o', 'cbba': 's', 'oracle': '^', 'norecovery': 'v', 'nolock': 'D'}


def plot_delta(stat_rows: List[dict], metrics: List[str], ref: str, path: Path) -> None:
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    scen = sorted({s['scenario'] for s in stat_rows})
    metrics = [m for m in metrics if any(s['metric'] == m for s in stat_rows)]
    if not scen or not metrics:
        return
    stat_rows = [s for s in stat_rows if s['metric'] in metrics]
    others = [o for o in METHOD_LABELS if o != ref and any(s['other'] == o for s in stat_rows)]
    fig, axes = plt.subplots(len(scen), len(metrics), squeeze=False, sharex=True,
                             figsize=(2.6 * len(metrics) + 0.6, 1.9 * len(scen) + 0.6))
    off = {o: (i - (len(others) - 1) / 2) * 0.14 for i, o in enumerate(others)}
    for i, sc in enumerate(scen):
        for j, m in enumerate(metrics):
            ax = axes[i][j]
            mt = pm.RUN_METRICS[m]
            cell_rows = [s for s in stat_rows if s['scenario'] == sc and s['metric'] == m]
            if i == 0:
                sign = '>0' if mt.higher_is_better else '<0'
                unit = f' [{mt.unit}]' if mt.unit else ''
                delta = '' if '\\Delta' in mt.label else 'Δ'
                ax.set_title(f'{delta}{mt.label}{unit}\n({sign}: {METHOD_LABELS.get(ref, ref)} better)',
                             fontsize=9)
            if not cell_rows:  # metric not defined in this scenario
                ax.text(0.5, 0.5, 'n/a', transform=ax.transAxes, ha='center', va='center',
                        color='#999999', fontsize=9)
                ax.set_yticks([])
                ax.spines[['top', 'right', 'left']].set_visible(False)
                ax.set_xticks(sorted({s['n'] for s in stat_rows}))
                if i == len(scen) - 1:
                    ax.set_xlabel('$N$')
                continue
            ax.axhline(0, color='#888888', lw=0.8, zorder=0)
            mags = [abs(s['mean_d']) for s in cell_rows if abs(s['mean_d']) > 0]
            if m in _LOG_METRICS and mags and max(mags) / min(mags) > 100:
                ax.set_yscale('symlog', linthresh=min(mags))  # CBBA's kappa ~1e3x the rest
            for o in others:
                rows = sorted((s for s in cell_rows if s['other'] == o), key=lambda s: s['n'])
                if not rows:
                    continue
                x = [s['n'] + off[o] for s in rows]
                y = [s['mean_d'] for s in rows]
                err = [[s['mean_d'] - s['ci_lo'] for s in rows],
                       [s['ci_hi'] - s['mean_d'] for s in rows]]
                ax.errorbar(x, y, yerr=err, fmt='none', ecolor=_COLORS.get(o, 'k'), lw=1.5,
                            capsize=0)
                sig = [not math.isnan(s.get('p_holm', float('nan'))) and s['p_holm'] < 0.05
                       for s in rows]
                for xi, yi, si in zip(x, y, sig):
                    ax.plot(xi, yi, _MARKERS.get(o, 'o'), ms=6, mec=_COLORS.get(o, 'k'),
                            mfc=_COLORS.get(o, 'k') if si else 'white', mew=1.5)
            ax.set_xticks(sorted({s['n'] for s in stat_rows}))
            ax.grid(axis='y', color='#e5e5e5', lw=0.6)
            ax.spines[['top', 'right']].set_visible(False)
            if j == 0:
                ax.set_ylabel(sc, fontsize=10)
            if i == len(scen) - 1:
                ax.set_xlabel('$N$')
    handles = [plt.Line2D([], [], color=_COLORS.get(o, 'k'), marker=_MARKERS.get(o, 'o'),
                          lw=1.5, label=f'{METHOD_LABELS.get(ref, ref)} − {METHOD_LABELS.get(o, o)}')
               for o in others]
    handles.append(plt.Line2D([], [], color='#555555', marker='o', mfc='white', lw=0,
                              label='open: n.s. after Holm'))
    fig.legend(handles=handles, loc='lower center', ncol=len(handles), frameon=False,
               fontsize=8, bbox_to_anchor=(0.5, 0.0))
    fig.tight_layout(rect=(0, 0.06, 1, 1))
    fig.savefig(path.with_suffix('.pdf'))
    fig.savefig(path.with_suffix('.png'), dpi=200)
    plt.close(fig)


def quality_report(records: List[dict], res: dict, baselines: Baselines, args) -> str:
    from collections import Counter
    lines = ['# Paired analysis: data-quality report', '',
             f'Campaigns: {", ".join(str(c) for c in args.campaigns)}  ',
             f'Reference method: `{args.ref}`; baseline scope: `{args.baseline_scope}`; '
             f'oracle solve time discounted: {not args.no_oracle_discount}; '
             f'sigma holds final utilization: {not args.legacy_sigma}; '
             f'Holm family: {args.holm_family}', '']
    st = Counter((r['scenario'], r['n'], r['method'], r.get('state') or 'n/a') for r in records)
    lines += ['## Runs by state', '', '| Scenario | N | Method | State | Runs |',
              '|---|---|---|---|---|']
    lines += [f'| {k[0]} | {k[1]} | {k[2]} | {k[3]} | {v} |' for k, v in sorted(st.items(),
              key=lambda kv: tuple(str(x) for x in kv[0]))]
    lines += ['', '## Usable runs per cell', '', '| Scenario | N | ' +
              ' | '.join(METHOD_LABELS.values()) + ' |', '|---|---|' + '---|' * len(METHOD_LABELS)]
    for cell in sorted(res['cells']):
        bm = res['cells'][cell]
        lines.append(f'| {cell[0]} | {cell[1]} | ' +
                     ' | '.join(str(len(bm.get(m, {}))) or '0' for m in METHOD_LABELS) + ' |')
    lines += ['', '## Missing pairs', '']
    lines += ([f'- {c["cell"][0]} N={c["cell"][1]} vs {c["method"]}: {c["reps"]}'
               for c in res['missing']] or ['None.'])
    by_kind = defaultdict(list)
    for i in res['issues']:
        by_kind[i['kind']].append(i)
    titles = {'unusable': 'Failed or unusable runs', 'schedule': 'Schedule mismatches (pair dropped)',
              'duplicate': 'Duplicate (cell, method, rep)', 'outlier': 'Makespan outliers',
              'incomplete': 'Incomplete coverage', 'comm': 'Communication not recorded',
              'oracle': 'Oracle solve time missing', 'event': 'Scheduled events not seen in bag',
              'reinspect': 'Re-inspections not re-visited',
              'horizon': 'Runs ending after the sigma_H horizon',
              'reinspect_excluded': 'Re-inspections excluded from T_reinsp (reason given)'}
    for kind, title in titles.items():
        lines += ['', f'## {title}', '']
        lines += [f'- `{i["run"]}`: {i["detail"]}' for i in by_kind.get(kind, [])] or ['None.']
    lines += ['', '## Nominal baselines used (rho, sigma)', '',
              '| Scenario | N | Method | Baseline of | T_nom (s) | AUC_nom | Source |',
              '|---|---|---|---|---|---|---|']
    for k, b in sorted(baselines.used.items(), key=lambda kv: tuple(str(x) for x in kv[0])):
        lines.append(f'| {k[0]} | {k[1]} | {k[2]} | {b["method"]} | {b["makespan"]:.1f} | '
                     f'{b["auc"]:.1f} | {b["source"]} |')
    no_base = sorted({(r['scenario'], r['n'], r['method']) for r in res['run_rows']
                      if r.get('rho') is None})
    if no_base:
        lines += ['', 'No baseline (rho, sigma undefined): ' +
                  ', '.join(f'{s} N={n} {m}' for s, n, m in no_base)]
    lines.append('')
    return '\n'.join(lines)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('campaigns', nargs='+', type=Path, help='results/campaign_* dirs')
    ap.add_argument('--baseline', nargs='*', type=Path, default=[],
                    help='extra campaign dirs with no-failure runs (S0) for rho/sigma')
    ap.add_argument('--legacy-baseline', type=Path, default=DEFAULT_LEGACY,
                    help='fallback no-failure curves (utilization_curves_all.json)')
    ap.add_argument('--baseline-scope', choices=['per_method', 'common'], default='common',
                    help='common (default, Guille 2026-12-09): one nominal per N, the reference '
                         "method's, for every method; per_method: each method's own nominal")
    ap.add_argument('--ref', default='decentralized')
    ap.add_argument('--others', nargs='*', default=None, help='methods to compare (default all)')
    ap.add_argument('--metrics', nargs='*', default=None, help='run metrics (default all)')
    ap.add_argument('--table-metrics', nargs='*',
                    default=['rho', 'sigma_H', 'dT_oracle'])
    ap.add_argument('--latency-metrics', nargs='*', default=['t_alloc', 't_reinsp', 'dT_nominal'])
    ap.add_argument('--legacy-metrics', nargs='*', default=['sigma', 'eta', 'loss_R'])
    ap.add_argument('--comm-metrics', nargs='*', default=['kappa', 'k_bytes', 'msgs', 'kbytes', 'lock_wait'])
    ap.add_argument('--safety-metrics', nargs='*', default=['d_min', 't_below_safety',
                                                              'lock_wait'])
    ap.add_argument('--figure-metrics', nargs='*', default=['rho', 'sigma_H', 'dT_oracle',
                                                              't_reinsp'])
    ap.add_argument('--metrics-module', nargs='*', type=Path, default=[],
                    help='extra .py files registering metrics (see paired_metrics.py)')
    ap.add_argument('--main-exclude', nargs='*', default=['norecovery'],
                    help='methods left out of Table 3 and the delta figure (kept elsewhere)')
    ap.add_argument('--holm-family', choices=['metric', 'scenario'], default='metric',
                    help="Holm family: all cells of a (metric, comparison) [default], "
                         "or per scenario as well")
    ap.add_argument('--no-oracle-discount', action='store_true')
    ap.add_argument('--legacy-sigma', action='store_true',
                    help='stop the AUC at the run end, as compute_degradation_metrics.py')
    ap.add_argument('--out', type=Path, default=DEFAULT_OUT)
    ap.add_argument('--refresh', action='store_true', help='rebuild the per-run cache')
    ap.add_argument('-v', '--verbose', action='store_true')
    args = ap.parse_args()

    for mod in args.metrics_module:
        spec = importlib.util.spec_from_file_location(mod.stem, mod)
        spec.loader.exec_module(importlib.util.module_from_spec(spec))
    metrics = args.metrics or list(pm.RUN_METRICS)

    records = collect(list(args.campaigns) + list(args.baseline), refresh=args.refresh,
                      verbose=args.verbose)
    baselines = Baselines(records, args.legacy_baseline, args.baseline_scope, args.ref,
                          sigma_hold=not args.legacy_sigma)
    ctx = Ctx(baseline=baselines, discount_oracle=not args.no_oracle_discount,
              sigma_hold=not args.legacy_sigma)
    targets = {c.name for c in args.campaigns}
    res = analyse([r for r in records if r['campaign'] in targets], ctx, args.ref,
                  args.others, metrics, holm_family=args.holm_family)

    out = args.out
    out.mkdir(parents=True, exist_ok=True)
    write_csv(out / 'runs.csv', res['run_rows'])
    write_csv(out / 'pairs.csv', res['pair_rows'])
    write_csv(out / 'paired_stats.csv', res['stat_rows'])
    write_csv(out / 'rep_stats.csv', res['rep_rows'])
    rl = METHOD_LABELS.get(args.ref, args.ref)
    cap = (f'Paired differences {rl} minus each method, '
           r'$\bar d \,[95\%\ \mathrm{CI}]$ over reps sharing the same seeded failure schedule. '
           r'Wilcoxon signed-rank, Holm-corrected across cells: $^{*}p<0.05$, $^{**}p<0.01$, '
           rf'$^{{***}}p<0.001$; bold: significant in favour of {rl}, $\dagger$: in favour of the '
           'other method.')
    def sel(names):
        return [m for m in names if m in metrics]
    tables = [('table_latency.tex', args.latency_metrics,
               cap.replace('Paired differences', 'Latencies: paired differences'), 'tab:latency_paired'),
              ('table_secondary_paired.tex', args.legacy_metrics, cap, 'tab:secondary_paired'),
              ('table_comm.tex', args.comm_metrics,
               cap.replace('Paired differences', 'Communication cost: paired differences'),
               'tab:comm_paired'),
              ('table_safety.tex', args.safety_metrics,
               cap.replace('Paired differences', 'Separation and lock cost: paired differences'),
               'tab:safety_paired')]
    for fname, names, caption, label in tables:
        (out / fname).write_text(latex_paired(res['stat_rows'], sel(names), args.ref,
                                              caption, label))
    # main outputs (Table 3, its absolute twin, the figure) leave out the methods the
    # paper does not describe; the secondary tables and CSVs keep every method
    main_stats = [r for r in res['stat_rows'] if r['other'] not in args.main_exclude]
    main_runs = [r for r in res['run_rows'] if r['method'] not in args.main_exclude]
    (out / 'table3_paired.tex').write_text(latex_paired(
        main_stats, sel(args.table_metrics), args.ref, cap, 'tab:resilience_paired'))
    (out / 'table3_absolute.tex').write_text(latex_absolute(
        main_runs, sel(args.table_metrics),
        r'Resilience metrics, mean $\pm$ sd (number of runs).', 'tab:resilience_all'))
    plot_delta(main_stats, [m for m in args.figure_metrics if m in metrics], args.ref,
               out / 'delta_ci')
    (out / 'data_quality.md').write_text(quality_report(records, res, baselines, args))

    n_use = len(res['run_rows'])
    print(f'[paired_analysis] {len(records)} runs read, {n_use} usable, '
          f'{len(res["stat_rows"])} paired comparisons, {len(res["issues"])} issues -> {out}')


if __name__ == '__main__':
    main()
