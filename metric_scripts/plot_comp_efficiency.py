#!/usr/bin/env python3
"""
metric_scripts/plot_comp_efficiency.py

Plot computational efficiency from a pre-computed CSV (results/comp_efficiency.csv).

Y axis : planning / auction time (ms, linear scale)
X axis : number of areas  OR  arena half-side (m)  — chosen via --xaxis
Color  : hue encodes architecture; lightness encodes fleet size (light=fewer drones)
Markers / line styles (architecture):
    filled circle  + solid line      — Centralized planner       (teal hue)
    hollow square  + dashed line     — Combinatorial Auction      (gold hue)
    hollow triangle+ dash-dot line   — CBBA                       (purple hue)

Usage:
    python3 metric_scripts/plot_comp_efficiency.py
    python3 metric_scripts/plot_comp_efficiency.py --xaxis arena_half
    python3 metric_scripts/plot_comp_efficiency.py --stat mean
    python3 metric_scripts/plot_comp_efficiency.py --std
    python3 metric_scripts/plot_comp_efficiency.py --save fig.png
    python3 metric_scripts/plot_comp_efficiency.py --save fig.eps
"""

__authors__ = 'Guillermo GP-Lenza'
__license__ = 'BSD-3-Clause'

import argparse
import csv
from collections import defaultdict
from pathlib import Path
from typing import Dict, List, Optional

import matplotlib.pyplot as plt
import matplotlib.ticker as ticker
import numpy as np
from matplotlib.lines import Line2D

SCRIPT_DIR  = Path(__file__).parent
PROJECT_DIR = SCRIPT_DIR.parent
DEFAULT_CSV = PROJECT_DIR / 'results' / 'comp_efficiency.csv'

# ---------------------------------------------------------------------------
# Color system
# ---------------------------------------------------------------------------
# Hue encodes architecture (CVD-safe triad: blue / vermillion / bluish-green,
# drawn from Okabe-Ito).  Lightness within each hue encodes fleet size:
# light = fewer drones, dark = more drones.
#
#   n_drones:  2           3           4              5
ARCH_RAMPS = {
    'centralized_planner': {
        2: '#80d4cc',   # teal light
        3: '#38b0a8',
        4: '#008080',   # teal
        5: '#005555',   # teal dark
    },
    'decentralized_auction': {
        2: '#ffe38f',   # gold light
        3: '#f5c240',
        4: '#c99a00',   # gold
        5: '#8f6d00',   # gold dark
    },
    'cbba': {
        2: '#d4a8e8',   # purple light
        3: '#b07dcc',
        4: '#8855b0',   # purple
        5: '#5c3080',   # purple dark
    },
}

# Representative shade used in legend architecture entries (darkest = most legible)
ARCH_LEGEND_COLOR = {
    'centralized_planner':  '#005555',
    'decentralized_auction': '#8f6d00',
    'cbba':                  '#5c3080',
}

# Visual encoding per architecture type
ARCH_STYLE = {
    'centralized_planner':   dict(label='Centralized',           marker='o', ls='-',           filled=True),
    'decentralized_auction': dict(label='Parallel Auction',      marker='s', ls='--',          filled=False),
    'cbba':                  dict(label='CBBA',                  marker='^', ls=(0, (4, 2, 1, 2)), filled=False),
}

# X-axis metadata for each supported field
XAXIS_META = {
    'n_areas':    {'label': 'Number of areas (problem size)'},
    'arena_half': {'label': 'Arena half-side (m)'},
}

# Chart chrome
SURFACE    = '#fcfcfb'
TEXT_INK   = '#52514e'
TEXT_MUTED = '#898781'
GRID_LINE  = '#e1e0d9'

# Neutral gray ramp used in the fleet-size legend row (light → dark)
FLEET_LEGEND_GRAY = {2: '#c0c0c0', 3: '#909090', 4: '#585858', 5: '#202020'}


# ---------------------------------------------------------------------------
# Data loading
# ---------------------------------------------------------------------------

def load_csv(csv_path: Path) -> Dict[str, Dict[int, List[dict]]]:
    """
    Returns a dict keyed by architecture type, each mapping
    n_drones -> list of row dicts, sorted by n_areas.
    """
    data: Dict[str, Dict[int, List[dict]]] = {k: defaultdict(list) for k in ARCH_STYLE}

    with open(csv_path, newline='') as f:
        for row in csv.DictReader(f):
            arch = row['type']
            if arch not in data:
                continue
            nd      = int(row['n_drones'])
            med_raw = row.get('median_ms', '').strip()
            ah_raw  = row.get('arena_half', '').strip()
            data[arch][nd].append({
                'n_areas':    int(row['n_areas']),
                'arena_half': float(ah_raw) if ah_raw else None,
                'median_ms':  float(med_raw) if med_raw else None,
                'mean_ms':    float(row['mean_ms']),
                'std_ms':     float(row['std_ms']),
            })

    for arch_rows in data.values():
        for rows in arch_rows.values():
            rows.sort(key=lambda r: r['n_areas'])

    return data


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def _centre(row: dict, stat: str) -> float:
    if stat == 'median':
        return row['median_ms'] if row['median_ms'] is not None else row['mean_ms']
    return row['mean_ms']


def _xvals(rows: List[dict], xfield: str) -> np.ndarray:
    return np.array([r[xfield] for r in rows], dtype=float)


def _aggregate_by_x(rows: List[dict], xfield: str) -> List[dict]:
    """Group rows sharing the same x value; use median across groups to suppress outliers."""
    groups: Dict[float, List[dict]] = defaultdict(list)
    for r in rows:
        xv = r[xfield]
        if xv is not None:
            groups[float(xv)].append(r)

    result = []
    for xv in sorted(groups):
        grp      = groups[xv]
        mean_ms  = float(np.median([r['mean_ms'] for r in grp]))
        std_ms   = float(np.median([r['std_ms']  for r in grp]))
        med_vals = [r['median_ms'] for r in grp if r['median_ms'] is not None]
        result.append({
            xfield:       xv,
            'n_areas':    grp[0]['n_areas'],
            'arena_half': grp[0].get('arena_half'),
            'mean_ms':    mean_ms,
            'std_ms':     std_ms,
            'median_ms':  float(np.median(med_vals)) if med_vals else None,
        })
    return result


def _x_axis_setup(ax, all_xs: np.ndarray, xfield: str) -> None:
    unique_xs = np.unique(all_xs)
    x_lo, x_hi = unique_xs.min(), unique_xs.max()
    if xfield == 'n_areas':
        ax.set_xlim(x_lo - 0.5, x_hi + 0.5)
    else:
        pad = (x_hi - x_lo) * 0.05 or 0.5
        ax.set_xlim(x_lo - pad, x_hi + pad)
    ax.xaxis.set_major_locator(ticker.FixedLocator(unique_xs.tolist()))
    ax.xaxis.set_minor_locator(ticker.NullLocator())


def _nice_ceil(value: float) -> float:
    if value <= 0:
        return 1.0
    exp  = np.floor(np.log10(value))
    frac = value / 10 ** exp
    for nice in (1, 2, 5, 10):
        if nice >= frac:
            return float(nice * 10 ** exp)
    return float(10 ** (exp + 1))


def _nice_step(y_top: float, target_ticks: int = 6) -> float:
    return _nice_ceil(y_top / target_ticks)


def _draw_series(ax, rows: List[dict], xfield: str, stat: str, show_std: bool,
                 color: str, style: dict, s: int = 36, lw: float = 1.4,
                 alpha_line: float = 0.75) -> None:
    xs = _xvals(rows, xfield)
    ys = np.array([_centre(r, stat) for r in rows])
    sd = np.array([r['std_ms']      for r in rows])

    ax.plot(xs, ys, color=color, linewidth=lw, linestyle=style['ls'],
            alpha=alpha_line, zorder=2)
    if style['filled']:
        ax.scatter(xs, ys, color=color, s=s, zorder=4, linewidths=0,
                   marker=style['marker'])
    else:
        ax.scatter(xs, ys, marker=style['marker'], s=s,
                   facecolors='none', edgecolors=color, linewidths=1.3, zorder=4)
    if show_std:
        ax.errorbar(xs, ys, yerr=sd, fmt='none', ecolor=color,
                    elinewidth=0.9, capsize=2, capthick=0.9, alpha=0.55, zorder=3)


# ---------------------------------------------------------------------------
# Plot
# ---------------------------------------------------------------------------

def plot(data: Dict[str, Dict[int, List[dict]]],
         xfield: str = 'n_areas',
         stat: str = 'median',
         show_std: bool = False,
         save_path: Optional[Path] = None) -> None:

    fleet_sizes = sorted({nd for arch_rows in data.values() for nd in arch_rows})
    present     = [arch for arch in ARCH_STYLE if data.get(arch)]
    meta        = XAXIS_META[xfield]

    fig, ax = plt.subplots(figsize=(9, 5.5))
    ax.set_facecolor(SURFACE)
    fig.patch.set_facecolor(SURFACE)

    all_xs: List[float] = []
    all_ys: List[float] = []

    # ── Main series ───────────────────────────────────────────────────────
    for arch in present:
        style     = ARCH_STYLE[arch]
        arch_rows = data[arch]
        ramp      = ARCH_RAMPS[arch]
        for nd in fleet_sizes:
            if nd not in arch_rows:
                continue
            rows = _aggregate_by_x(
                [r for r in arch_rows[nd] if r[xfield] is not None], xfield)
            if not rows:
                continue
            c = ramp[nd]
            all_xs.extend(_xvals(rows, xfield).tolist())
            all_ys.extend([_centre(r, stat) for r in rows])
            _draw_series(ax, rows, xfield, stat, show_std, c, style)

    # ── Inset: zoomed auction methods only ────────────────────────────────
    auction_archs = [a for a in ('decentralized_auction',) if a in present]
    axins = ax.inset_axes([0.10, 0.52, 0.34, 0.44])
    axins.set_facecolor('white')
    axins.patch.set_visible(True)

    ins_ys: List[float] = []
    ins_xs: List[float] = []
    for arch in auction_archs:
        style     = ARCH_STYLE[arch]
        arch_rows = data[arch]
        ramp      = ARCH_RAMPS[arch]
        for nd in fleet_sizes:
            if nd not in arch_rows:
                continue
            rows = _aggregate_by_x(
                [r for r in arch_rows[nd] if r[xfield] is not None], xfield)
            if not rows:
                continue
            xs_i = _xvals(rows, xfield)
            ys_i = np.array([_centre(r, stat) for r in rows])
            ins_xs.extend(xs_i.tolist())
            ins_ys.extend(ys_i.tolist())
            _draw_series(axins, rows, xfield, stat, show_std, ramp[nd], style,
                         s=20, lw=1.2, alpha_line=0.80)

    y_lo_i, y_hi_i = min(ins_ys), max(ins_ys)
    y_pad_i = max((y_hi_i - y_lo_i) * 0.5, 2.0)
    axins.set_ylim(y_lo_i - y_pad_i, y_hi_i + y_pad_i)
    _x_axis_setup(axins, np.array(ins_xs), xfield)
    axins.xaxis.set_major_locator(
        ticker.MaxNLocator(nbins=5, integer=(xfield == 'n_areas')))
    axins.tick_params(colors=TEXT_INK, labelsize=12)
    for spine in axins.spines.values():
        spine.set_visible(True)
        spine.set_color('#c3c2b7')
        spine.set_linewidth(0.8)
    axins.grid(True, which='major', color=GRID_LINE, linewidth=0.6, zorder=0)
    axins.set_title('Parallel Auction (zoom)', fontsize=12, color=TEXT_MUTED, pad=3)
    axins.set_ylabel('ms', fontsize=12, color=TEXT_MUTED)

    # ── Main axes ─────────────────────────────────────────────────────────
    y_top   = _nice_ceil(max(all_ys) * 1.10)
    y_major = _nice_step(y_top, target_ticks=6)
    y_minor = y_major / 2

    ax.set_ylim(0, y_top)
    _x_axis_setup(ax, np.array(all_xs), xfield)
    ax.set_xlabel(meta['label'], fontsize=16, color=TEXT_INK)
    ax.set_ylabel(f'Computation time (ms, {stat})', fontsize=16, color=TEXT_INK)
    ax.tick_params(colors=TEXT_INK, labelsize=14)
    ax.spines[['top', 'right']].set_visible(False)
    ax.spines[['left', 'bottom']].set_color('#c3c2b7')
    ax.yaxis.set_major_locator(ticker.MultipleLocator(y_major))
    ax.yaxis.set_minor_locator(ticker.MultipleLocator(y_minor))
    ax.grid(True, which='major', color=GRID_LINE, linewidth=0.8, zorder=0)
    ax.grid(True, which='minor', color=GRID_LINE, linewidth=0.4, linestyle=':', zorder=0)

    # ── Legend ────────────────────────────────────────────────────────────
    # Row 1 — architecture: hue + marker + line style
    arch_handles = [
        Line2D([0], [0],
               marker=ARCH_STYLE[a]['marker'],
               color=ARCH_LEGEND_COLOR[a],
               linestyle=ARCH_STYLE[a]['ls'],
               linewidth=1.4,
               markersize=7,
               markerfacecolor=ARCH_LEGEND_COLOR[a] if ARCH_STYLE[a]['filled'] else 'none',
               markeredgecolor=ARCH_LEGEND_COLOR[a],
               markeredgewidth=1.3,
               label=ARCH_STYLE[a]['label'])
        for a in present
    ]
    # Row 2 — fleet size: neutral gray gradient (light → dark = fewer → more drones)
    fleet_handles = [
        Line2D([0], [0], marker='o', color=FLEET_LEGEND_GRAY[nd], linestyle='none',
               markersize=7, markeredgewidth=0, label=f'{nd} drones')
        for nd in fleet_sizes
    ]
    spacer = Line2D([0], [0], linestyle='none', label='')

    # Two-row layout: architectures on row 1, fleet sizes on row 2.
    # Pad each row to equal width with spacers so columns align.
    n_arch = len(arch_handles)
    n_fleet = len(fleet_handles)
    ncol = max(n_arch, n_fleet)
    arch_row  = list(arch_handles)  + [spacer] * (ncol - n_arch)
    fleet_row = list(fleet_handles) + [spacer] * (ncol - n_fleet)
    ax.legend(
        handles=[*arch_row, *fleet_row],
        fontsize=13,
        framealpha=0.92,
        frameon=True,
        edgecolor=GRID_LINE,
        ncol=ncol,
        loc='upper center',
        bbox_to_anchor=(0.5, -0.18),
        bbox_transform=ax.transAxes,
        columnspacing=1.2,
        handletextpad=0.5,
    )

    fig.subplots_adjust(bottom=0.26, top=0.96, left=0.12, right=0.97)

    if save_path:
        fig.savefig(save_path, dpi=150, bbox_inches='tight', facecolor=SURFACE)
        print(f'[plot] saved -> {save_path}')
    else:
        plt.show()


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main() -> None:
    parser = argparse.ArgumentParser(
        description='Plot computational efficiency (centralized vs. auction methods) from CSV',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
examples:
  python3 metric_scripts/plot_comp_efficiency.py
  python3 metric_scripts/plot_comp_efficiency.py --xaxis arena_half
  python3 metric_scripts/plot_comp_efficiency.py --csv results/comp_efficiency.csv
  python3 metric_scripts/plot_comp_efficiency.py --save results/comp_efficiency.png
  python3 metric_scripts/plot_comp_efficiency.py --save results/comp_efficiency.eps
""")
    parser.add_argument('--csv',   type=Path, default=DEFAULT_CSV)
    parser.add_argument('--xaxis', choices=['n_areas', 'arena_half'], default='n_areas',
                        help='X-axis variable: n_areas (default) or arena_half')
    parser.add_argument('--stat',  choices=['median', 'mean'], default='median',
                        help='Central tendency (default: median; falls back to mean)')
    parser.add_argument('--std',   action='store_true', default=False,
                        help='Overlay ±1 std deviation error bars')
    parser.add_argument('--save',  type=Path, default=None,
                        help='Save figure to path instead of displaying (png/eps/pdf)')
    args = parser.parse_args()

    if not args.csv.exists():
        print(f'[error] CSV not found: {args.csv}')
        raise SystemExit(1)

    data = load_csv(args.csv)
    for arch, arch_rows in data.items():
        n = sum(len(v) for v in arch_rows.values())
        if n:
            print(f'[data] {arch}: {n} rows, fleet sizes {sorted(arch_rows)}')

    plot(data, xfield=args.xaxis, stat=args.stat,
         show_std=args.std, save_path=args.save)


if __name__ == '__main__':
    main()
