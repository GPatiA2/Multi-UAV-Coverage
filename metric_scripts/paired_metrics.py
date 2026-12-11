#!/usr/bin/env python3
"""paired_metrics.py -- pluggable metric definitions for the paired analysis.

Two kinds of metric, both registered with a decorator:

  @run_metric(...)   f(rec, ctx) -> float | None
      one value per run, from its record (paired_runs.py) and a context with
      the nominal baseline of its (n, method).  Paired differences
      d_r = ref - other are taken on these.

  @rep_metric(...)   f(by_method, ctx) -> float | None
      one value per (cell, rep) that needs several methods of the same rep,
      e.g. the fraction of the optimum recovered, which uses the auction,
      oracle and no-recovery runs of that rep.  by_method maps method -> rec.

Adding a metric = adding a decorated function here, or in any module passed
to paired_analysis.py with --metrics-module (it is imported, and its
decorators register into the same tables).  Each metric declares a LaTeX
label, a unit, its direction (higher_is_better) and an optional `scenarios`
filter, which paired_analysis.py uses for the table, the figure and the
sign of "who wins".

Context (ctx) fields:
  ctx.baseline(rec)  -> {'makespan', 'auc', 'n', 'source'} or None: the nominal
                        (no-failure) reference for rec's (n, method), see
                        paired_analysis.Baselines
  ctx.discount_oracle -> bool: subtract logged oracle solve time
  ctx.sigma_hold     -> bool: hold final utilization after the run ends (auc_at)
  ctx.peer(rec, m)   -> the run of method m in rec's (scenario, N, rep), or None
  ctx.horizon(rec)   -> common post-failure horizon H_r of rec's rep, or None
"""

__authors__ = 'Guillermo GP-Lenza'
__license__ = 'BSD-3-Clause'

import csv
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Dict, List, Optional

RUN_METRICS: Dict[str, 'Metric'] = {}
REP_METRICS: Dict[str, 'Metric'] = {}


@dataclass
class Metric:
    name: str
    fn: Callable
    label: str                      # LaTeX, e.g. r'$\rho$'
    unit: str = ''
    higher_is_better: bool = True
    fmt: str = '{:.3f}'
    scenarios: Optional[List[str]] = None   # None = every scenario
    needs: List[str] = field(default_factory=list)   # rep metrics: methods required
    exclude_methods: List[str] = field(default_factory=list)  # not measured for these
    description: str = ''

    def applies(self, scenario: str, method: Optional[str] = None) -> bool:
        return ((self.scenarios is None or scenario in self.scenarios)
                and method not in self.exclude_methods)


def run_metric(name: str, **kw):
    def deco(fn):
        RUN_METRICS[name] = Metric(name=name, fn=fn, description=(fn.__doc__ or '').strip(), **kw)
        return fn
    return deco


def rep_metric(name: str, **kw):
    def deco(fn):
        REP_METRICS[name] = Metric(name=name, fn=fn, description=(fn.__doc__ or '').strip(), **kw)
        return fn
    return deco


# ---------------------------------------------------------------------------
# Curve helpers
# ---------------------------------------------------------------------------

def auc_at(steps: List[list], t_max: float, hold: bool = True) -> float:
    """Area under the right-continuous utilization step function on [0, t_max].

    hold=True keeps the final utilization after the run's last step (a run that
    finished before t_max keeps its coverage).  hold=False reproduces
    compute_degradation_metrics.auc_at, which stops integrating at the last
    step and so penalizes runs that finish early (the sigma < 1 with rho > 1
    inconsistency noted in the revision plan)."""
    total = 0.0
    for i in range(1, len(steps)):
        t0, u0 = steps[i - 1]
        t1 = steps[i][0]
        if t0 >= t_max:
            break
        w = min(t1, t_max) - t0
        if w > 0:
            total += u0 * w
    if hold and steps and steps[-1][0] < t_max:
        total += steps[-1][1] * (t_max - steps[-1][0])
    return total


def oracle_solve_s(rec: dict) -> float:
    return sum(d for _, d in ((rec.get('bag') or {}).get('oracle_solves') or []))


# Written by metric_scripts/oracle_freeze.py: per oracle re-plan, the interval during
# which the re-plan holds the fleet (PAUSE to the last survivor's new EXECUTE). The
# oracle is a reference for plan quality, so this whole interval is discounted.
ORACLE_FREEZE = Path(__file__).resolve().parent.parent / 'results' / 'paired_analysis' / 'oracle_freeze.csv'
_freeze_rows: Optional[Dict[str, List[tuple]]] = None


def oracle_intervals(rec: dict) -> List[tuple]:
    """[(start, duration)] to discount for an oracle run: the measured freezes when
    oracle_freeze.csv has the run, else each solve alone (ending at its fact)."""
    global _freeze_rows
    if _freeze_rows is None:
        _freeze_rows = {}
        if ORACLE_FREEZE.exists():
            with ORACLE_FREEZE.open() as f:
                for row in csv.DictReader(f):
                    _freeze_rows.setdefault(row['run'], []).append(
                        (float(row['t_freeze']), float(row['freeze_s'])))
    if rec['run'] in _freeze_rows:
        return _freeze_rows[rec['run']]
    return [(ts - d, d) for ts, d in ((rec.get('bag') or {}).get('oracle_solves') or [])]


def adjusted_steps(rec: dict, ctx) -> Optional[List[list]]:
    """Utilization curve with the oracle's re-plan time removed: each interval
    (start, duration) from oracle_intervals is cut out of the time axis."""
    bag = rec.get('bag') or {}
    steps = bag.get('steps')
    if not steps:
        return None
    iv = oracle_intervals(rec) if ctx.discount_oracle else []
    if not iv:
        return steps
    out = []
    for t, u in steps:
        shift = sum(min(max(t - a, 0.0), d) for a, d in iv)
        out.append([max(0.0, t - shift), u])
    return out


def adjusted_makespan(rec: dict, ctx) -> Optional[float]:
    ms = rec['metrics'].get('makespan')
    if ms is None:
        return None
    iv = oracle_intervals(rec) if ctx.discount_oracle else []
    return ms - sum(d for _, d in iv)


# the hybrid talks to its central planner over plain ROS topics, not the CA
# gateway that comm_metrics.py counts, so its zeros are "not measured"
_NO_GATEWAY = ['centralized']
# scenarios with drone failures (oracle and no-recovery exist only there)
_DRONE_FAILURE = ['S1', 'S2', 'S4']


# ---------------------------------------------------------------------------
# Per-run metrics
# ---------------------------------------------------------------------------

# no-recovery ends early with the failed drone's share uncovered: rho, which
# only sees the makespan, would rate it as the most resilient (Guille 2026-12-09)
@run_metric('rho', label=r'$\rho$', exclude_methods=['norecovery'])
def rho(rec, ctx):
    """Time-based resilience, rho = exp(-(T - T_nom) / T_nom) (Feng et al. 2022),
    T_nom = mean nominal makespan of the run's (n, method); oracle solve time
    discounted from T."""
    b = ctx.baseline(rec)
    t = adjusted_makespan(rec, ctx)
    if not b or t is None or b['makespan'] <= 0:
        return None
    return math.exp(-(t - b['makespan']) / b['makespan'])


@run_metric('sigma', label=r'$\sigma$')
def sigma(rec, ctx):
    """Performance area ratio, sigma = AUC_run(T_nom) / AUC_nom(T_nom), capped
    at 1 (Zhou et al. 2024), same horizon and cap as compute_degradation_metrics."""
    b = ctx.baseline(rec)
    steps = adjusted_steps(rec, ctx)
    if not b or not steps or b['auc'] <= 0:
        return None
    return min(1.0, auc_at(steps, b['makespan'], ctx.sigma_hold) / b['auc'])


@run_metric('makespan', label=r'$T$', unit='s', higher_is_better=False, fmt='{:.1f}')
def makespan(rec, ctx):
    """Mission makespan (first pose to last pose), oracle solve time discounted."""
    return adjusted_makespan(rec, ctx)


@run_metric('coverage', label=r'$C$', higher_is_better=True)
def coverage(rec, ctx):
    """Fraction of mission waypoints visited by the end of the run, from the bag
    (current VISIT_THRESHOLD); metrics.yaml `utilization` when there is no bag pass."""
    steps = (rec.get('bag') or {}).get('steps')
    return steps[-1][1] if steps else rec['metrics'].get('utilization')


@run_metric('msgs', exclude_methods=_NO_GATEWAY, label=r'$M$', unit='msgs', higher_is_better=False, fmt='{:.0f}')
def msgs(rec, ctx):
    """Inter-drone messages sent over the gateway (lock + auction + other)."""
    m = rec['metrics']
    keys = ('msgs_lock', 'msgs_auction', 'msgs_other')
    return sum(m[k] for k in keys) if all(k in m for k in keys) else None


@run_metric('kbytes', exclude_methods=_NO_GATEWAY, label=r'$B$', unit='kB', higher_is_better=False, fmt='{:.1f}')
def kbytes(rec, ctx):
    """Inter-drone payload bytes, in kB."""
    m = rec['metrics']
    keys = ('bytes_lock', 'bytes_auction', 'bytes_other')
    return sum(m[k] for k in keys) / 1e3 if all(k in m for k in keys) else None


@run_metric('lock_wait', exclude_methods=_NO_GATEWAY, label=r'$W_{\mathrm{lock}}$', unit='s', higher_is_better=False,
            fmt='{:.2f}')
def lock_wait(rec, ctx):
    """Total path-lock waiting time over the fleet (comm_metrics.py)."""
    return rec['metrics'].get('lock_wait_total_s')


@run_metric('lock_wait_p95', exclude_methods=_NO_GATEWAY, label=r'$W^{95}_{\mathrm{lock}}$', unit='s',
            higher_is_better=False, fmt='{:.3f}')
def lock_wait_p95(rec, ctx):
    """95th percentile of the per-segment path-lock wait."""
    return rec['metrics'].get('lock_wait_p95_s')


# ---------------------------------------------------------------------------
# Rep-level metrics (several methods of the same rep)
# ---------------------------------------------------------------------------

def _recovered(by_method, ctx, metric: str, method: str) -> Optional[float]:
    """(x_m - x_NR) / (x_OR - x_NR) for a run metric x, same rep.  rho and sigma
    are taken against one common nominal (the reference method's), otherwise a
    method with a slow nominal would get credit for it."""
    fn = RUN_METRICS[metric].fn
    ctx = ctx.common()
    vals = {}
    for m in (method, 'oracle', 'norecovery'):
        if m not in by_method:
            return None
        vals[m] = fn(by_method[m], ctx)
        if vals[m] is None:
            return None
    gap = vals['oracle'] - vals['norecovery']
    if abs(gap) < 1e-9:
        return None
    return (vals[method] - vals['norecovery']) / gap



for _m in ('rho', 'sigma', 'makespan'):
    for _meth, _short in (('decentralized', 'auc'), ('cbba', 'cbba'), ('centralized', 'hyb')):
        def _f(by_method, ctx, _m=_m, _meth=_meth):
            return _recovered(by_method, ctx, _m, _meth)
        _f.__doc__ = (f'Fraction of the oracle-vs-no-recovery gap in {_m} closed by '
                      f'{_meth}: (x_m - x_NR)/(x_OR - x_NR), same rep.')
        rep_metric(f'recov_{_m}_{_short}', label=rf'$F_{{{RUN_METRICS[_m].label.strip("$")}}}$',
                   scenarios=_DRONE_FAILURE, needs=[_meth, 'oracle', 'norecovery'])(_f)


# ---------------------------------------------------------------------------
# Resilience metrics (metrics/resilience_metrics.md, approved 2026-11-27)
#
# These read other runs of the same rep through ctx.peer(rec, method) and the
# common post-failure horizon ctx.horizon(rec):
#   H_r = max over methods != norecovery of (T_r^m - t_{f,r}^m)
# ---------------------------------------------------------------------------

def t_fail(rec: dict) -> Optional[float]:
    """First drone failure (KB `droneStatus failed`, or the hybrid's STOP), s from t0."""
    return (rec.get('bag') or {}).get('t_fail')


def post_failure_window(rec: dict, ctx) -> Optional[float]:
    t = adjusted_makespan(rec, ctx)
    tf = t_fail(rec)
    return None if t is None or tf is None else t - tf


SIGMA_H_FACTOR = 2.0
_NOMINAL_METHODS = ('centralized', 'decentralized', 'cbba')


def sigma_h_horizon(rec, ctx) -> Optional[float]:
    """Fixed horizon for sigma_H, independent of the run being scored:
    2 x the same-rep oracle makespan (S1, S2, S4); in S3, which has no oracle,
    2 x the slowest S0 nominal makespan for that N.  The factor 2 leaves every
    run that completes inside H (the slowest reaches 1.66 x T_OR and
    1.13 x the slowest nominal)."""
    orc = ctx.peer(rec, 'oracle')
    if orc is not None:
        t = adjusted_makespan(orc, ctx)
        return None if t is None else SIGMA_H_FACTOR * t
    if rec['scenario'] in _DRONE_FAILURE:
        return None  # oracle run missing: leave the rep out rather than mix horizons
    noms = [b['makespan'] for b in (ctx.baseline(rec, method=m) for m in _NOMINAL_METHODS) if b]
    return SIGMA_H_FACTOR * max(noms) if noms else None


@run_metric('sigma_H', label=r'$\sigma_H$')
def sigma_H(rec, ctx):
    """Mean coverage over a fixed horizon, sigma_H = (1/H) int_0^H Q(t) dt, with
    H = sigma_h_horizon (2 x oracle makespan, or 2 x the slowest S0 nominal
    in S3).  Every run holds its final coverage until H, so a run that
    stops with work uncovered (no-recovery) keeps paying for it."""
    steps, h = adjusted_steps(rec, ctx), sigma_h_horizon(rec, ctx)
    if not steps or not h:
        return None
    return auc_at(steps, h) / h


@run_metric('sigma_Hf', label=r'$\sigma_H^{f}$', scenarios=_DRONE_FAILURE)
def sigma_Hf(rec, ctx):
    """sigma_H over the post-failure window only: (1/(H - t_f)) int_{t_f}^H Q(t) dt,
    with the run's own failure instant; the pre-failure part, almost equal for
    every method, no longer dilutes the difference."""
    steps, h, tf = adjusted_steps(rec, ctx), ctx.rep_end(rec), t_fail(rec)
    if not steps or not h or tf is None or h <= tf:
        return None
    return (auc_at(steps, h) - auc_at(steps, tf)) / (h - tf)


@run_metric('loss_R', label=r'$\mathcal{R}$', unit='s', higher_is_better=False, fmt='{:.1f}',
            scenarios=_DRONE_FAILURE)
def loss_R(rec, ctx):
    """M1 post-failure resilience loss (Bruneau triangle on the coverage curve):
    R = int_0^H (1 - Q(t_f + tau)) dtau, H = common horizon of the rep, curve held
    at its final value after the run ends (censors what is never inspected)."""
    steps, tf, h = adjusted_steps(rec, ctx), t_fail(rec), ctx.horizon(rec)
    if not steps or tf is None or h is None:
        return None
    covered = auc_at(steps, tf + h) - auc_at(steps, tf)
    return h - covered


@run_metric('eta', label=r'$\eta$', scenarios=_DRONE_FAILURE,
            exclude_methods=['oracle', 'norecovery'])
def eta(rec, ctx):
    """M2 recovery efficacy, eta = (R_NR - R_m) / (R_NR - R_OR), same rep:
    0 = as no recovery, 1 = as the oracle (> 1 possible: the oracle pays its solve)."""
    nr, orc = ctx.peer(rec, 'norecovery'), ctx.peer(rec, 'oracle')
    if nr is None or orc is None:
        return None
    r_m, r_nr, r_or = loss_R(rec, ctx), loss_R(nr, ctx), loss_R(orc, ctx)
    if None in (r_m, r_nr, r_or) or abs(r_nr - r_or) < 1e-9:
        return None
    return (r_nr - r_m) / (r_nr - r_or)


@run_metric('t_react', label=r'$T_{\mathrm{react}}$', unit='s', higher_is_better=False,
            fmt='{:.2f}', scenarios=_DRONE_FAILURE, exclude_methods=['norecovery'])
def t_react(rec, ctx):
    """M3a reaction latency: failure to the replanned EXECUTE reaching the
    survivors (metrics.yaml `reassignment`, mean over failures)."""
    return rec['metrics'].get('reassignment')


# Written by metric_scripts/react_breakdown.py (reads the bags again, so it is
# a separate step); one row per failure, averaged per run below.
REACT_BREAKDOWN = Path(__file__).resolve().parent.parent / 'results' / 'paired_analysis' / 'react_breakdown.csv'
_react_rows: Optional[Dict[str, Dict[str, List[float]]]] = None


def _react(rec, col: str) -> Optional[float]:
    global _react_rows
    if _react_rows is None:
        _react_rows = {}
        if REACT_BREAKDOWN.exists():
            with REACT_BREAKDOWN.open() as f:
                for row in csv.DictReader(f):
                    for k, v in row.items():
                        if v and k.startswith(('t_', 'k_', 'm_')):
                            _react_rows.setdefault(row['run'], {}).setdefault(k, []).append(float(v))
    vs = _react_rows.get(rec['run'], {}).get(col)
    return sum(vs) / len(vs) if vs else None


@run_metric('t_alloc', label=r'$T_{\mathrm{alloc}}$', unit='s', higher_is_better=False,
            fmt='{:.2f}', scenarios=_DRONE_FAILURE, exclude_methods=['norecovery'])
def t_alloc(rec, ctx):
    """M3a' allocation latency without orchestration (react_breakdown.py):
    auction/CBBA KB auctionStatus started -> last completed; hybrid in-process
    solve; oracle its solveTime (the OR-Tools time limit)."""
    return _react(rec, 't_alloc')


@run_metric('t_overhead', label=r'$T_{\mathrm{orch}}$', unit='s', higher_is_better=False,
            fmt='{:.2f}', scenarios=_DRONE_FAILURE, exclude_methods=['norecovery'])
def t_overhead(rec, ctx):
    """T_react - T_alloc measured per failure from the injection: fixed holds,
    detection, mission/behavior start-up and KB handlers."""
    return _react(rec, 't_overhead')


@run_metric('kappa', label=r'$\kappa$', unit='B/wp', higher_is_better=False, fmt='{:.0f}',
            scenarios=_DRONE_FAILURE, exclude_methods=['oracle', 'norecovery'])
def kappa(rec, ctx):
    """M5a recovery communication per redistributed waypoint (react_breakdown.py):
    inter-agent bytes from the injection to the recovery EXECUTE (+2 s), over the
    failed drone's waypoints still unvisited at injection; summed over failures."""
    _react(rec, 'k_bytes')  # loads the CSV
    rows = _react_rows.get(rec['run'], {})
    b, m = rows.get('k_bytes'), rows.get('m_lost')
    return sum(b) / sum(m) if b and m and sum(m) > 0 else None


@run_metric('k_bytes', label=r'$B_{\mathrm{rec}}$', unit='kB', higher_is_better=False,
            fmt='{:.1f}', scenarios=_DRONE_FAILURE, exclude_methods=['oracle', 'norecovery'])
def k_bytes(rec, ctx):
    """Recovery inter-agent bytes per failure (kB), same window as kappa."""
    v = _react(rec, 'k_bytes')
    return None if v is None else v / 1e3


@run_metric('t_reinsp', label=r'$T_{\mathrm{reinsp}}$', unit='s', higher_is_better=False,
            fmt='{:.1f}', scenarios=['S3', 'S4'])
def t_reinsp(rec, ctx):
    """M3b re-inspection delay: panel anomaly to the first fly-over of that
    panel, mean over the run's anomalies that were re-visited."""
    ds = [e['delay'] for e in (rec.get('bag') or {}).get('reinspections', [])
          if e.get('delay') is not None]
    return sum(ds) / len(ds) if ds else None


# defined wherever the rep has an oracle run (S1, S2, S4, and S3 since its oracle runs)
@run_metric('dT_oracle', label=r'$\Delta T_{\mathrm{OR}}$', higher_is_better=False,
            exclude_methods=['oracle', 'norecovery'])
def dT_oracle(rec, ctx):
    """M4 makespan overhead over the same-rep oracle, T_m / T_OR - 1 (the
    oracle's solve time discounted).  Replaces rho."""
    orc = ctx.peer(rec, 'oracle')
    t, t_or = adjusted_makespan(rec, ctx), adjusted_makespan(orc, ctx) if orc else None
    return None if t is None or not t_or else t / t_or - 1


@run_metric('dT_nominal', label=r'$\Delta T_{\mathrm{nom}}$', higher_is_better=False,
            scenarios=['S3'])
def dT_nominal(rec, ctx):
    """M4 for S3 (no oracle): T_m / T_nom - 1 against ONE nominal per N (the
    reference method's), not each method's own."""
    b = ctx.baseline(rec, common=True)
    t = adjusted_makespan(rec, ctx)
    return None if not b or t is None else t / b['makespan'] - 1


@run_metric('d_min', label=r'$d_{\min}$', unit='m', fmt='{:.2f}')
def d_min(rec, ctx):
    """M5b minimum 3D distance between airborne drones over the run."""
    return ((rec.get('bag') or {}).get('separation') or {}).get('d_min')


@run_metric('t_below_safety', label=r'$T_{<d_s}$', unit='s', higher_is_better=False,
            fmt='{:.1f}')
def t_below_safety(rec, ctx):
    """M5b time with some pair of airborne drones closer than the 1.5 m
    path-lock safety distance."""
    return ((rec.get('bag') or {}).get('separation') or {}).get('t_below_safety')
