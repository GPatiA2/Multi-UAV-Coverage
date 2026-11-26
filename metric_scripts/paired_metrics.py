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
"""

__authors__ = 'Guillermo GP-Lenza'
__license__ = 'BSD-3-Clause'

import math
from dataclasses import dataclass, field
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


def adjusted_steps(rec: dict, ctx) -> Optional[List[list]]:
    """Utilization curve, with oracle solve time removed: every step after a
    solve fact is shifted left by that solve's duration (the solve is assumed
    to block the fleet; the fact is asserted when the solve has finished)."""
    bag = rec.get('bag') or {}
    steps = bag.get('steps')
    if not steps:
        return None
    solves = bag.get('oracle_solves') or []
    if not (ctx.discount_oracle and solves):
        return steps
    out = []
    for t, u in steps:
        shift = sum(d for ts, d in solves if ts <= t)
        out.append([max(0.0, t - shift), u])
    return out


def adjusted_makespan(rec: dict, ctx) -> Optional[float]:
    ms = rec['metrics'].get('makespan')
    if ms is None:
        return None
    return ms - (oracle_solve_s(rec) if ctx.discount_oracle else 0.0)


# the hybrid talks to its central planner over plain ROS topics, not the CA
# gateway that comm_metrics.py counts, so its zeros are "not measured"
_NO_GATEWAY = ['centralized']


# ---------------------------------------------------------------------------
# Per-run metrics
# ---------------------------------------------------------------------------

@run_metric('rho', label=r'$\rho$')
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
    """Fraction of mission waypoints visited by the end of the run
    (metrics.yaml `utilization`, i.e. capacity utilization)."""
    return rec['metrics'].get('utilization')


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


_DRONE_FAILURE = ['S1', 'S2', 'S4']

for _m in ('rho', 'sigma', 'makespan'):
    for _meth, _short in (('decentralized', 'auc'), ('cbba', 'cbba'), ('centralized', 'hyb')):
        def _f(by_method, ctx, _m=_m, _meth=_meth):
            return _recovered(by_method, ctx, _m, _meth)
        _f.__doc__ = (f'Fraction of the oracle-vs-no-recovery gap in {_m} closed by '
                      f'{_meth}: (x_m - x_NR)/(x_OR - x_NR), same rep.')
        rep_metric(f'recov_{_m}_{_short}', label=rf'$F_{{{RUN_METRICS[_m].label.strip("$")}}}$',
                   scenarios=_DRONE_FAILURE, needs=[_meth, 'oracle', 'norecovery'])(_f)
