#!/usr/bin/env python3
"""
Composite 2×2 figure of baseline-normalised inspection-rate curves
for all four failure scenarios.

Each panel shows actual_rate(t) − baseline_rate(t) aligned so t=0 is
the first disruption event, estimated via a causal exponential kernel
(default τ=8 s) and smoothed with a Gaussian filter (σ=5 s).

A single shared legend is placed below the 2×2 grid.

Usage:
    python3 metric_scripts/plot_relative_composite.py \\
        --from-json  IC-DCPP/figures/utilization_curves.json \\
        --ft-json    IC-DCPP/figures/utilization_curves_ft.json \\
        --figures-dir IC-DCPP/figures \\
        --modes powell decentralized cbba
"""

import argparse
import json
import sys
from pathlib import Path

import matplotlib.colors as mcolors
import numpy as np
from scipy.ndimage import gaussian_filter1d

SCRIPT_DIR  = Path(__file__).parent
PROJECT_DIR = SCRIPT_DIR.parent

# Locate the derivative script to reuse its helpers
_DERIV_DIR = PROJECT_DIR / 'CS_D7.5' / 'figures' / 'utilization' / 'rate_relative'
sys.path.insert(0, str(_DERIV_DIR))
from plot_utilization_derivative import (
    kernel_rate, _no_failure_rate, _COLORS, _MODE_LABELS, _MODES,
    _setup_rcparams,
)

# ---------------------------------------------------------------------------
# Scenario order and labels
# ---------------------------------------------------------------------------

SCENARIOS = [
    ('run_1_drone_failure',     'S1: Single drone failure'),
    ('run_multi_drone_failure', 'S2: Multi-drone failure'),
    ('run_multi_panel_failure', 'S3: Multi-panel anomaly'),
    ('run_drone_panel_failure', 'S4: Combined drone + panel'),
]

_FRIENDLY = {
    'hybrid':        'centralized',
    'powell':        'centralized_powell',
    'decentralized': 'decentralized',
    'cbba':          'decentralized_cbba',
}

# ---------------------------------------------------------------------------
# Core computation (mirrors generate_rate_difference_figures, single panel)
# ---------------------------------------------------------------------------

def _compute_panel(curves, grp_key, modes, tau, diff_sigma, t_before, t_after):
    """Return aligned run diffs, mean, and median extra-failure offsets."""
    N = 500
    xs_out = np.linspace(-t_before, t_after, 300)
    dt_out = xs_out[1] - xs_out[0]

    grp = [d for d in curves if d['group'] == grp_key and d.get('failure_times')]
    if not grp:
        return None

    x_max = max(d['steps'][-1][0] for d in grp)

    extra_offsets: list[list[float]] = []
    for d in grp:
        for i, t in enumerate(d['failure_times'][1:], start=1):
            while len(extra_offsets) < i:
                extra_offsets.append([])
            extra_offsets[i - 1].append(t - d['failure_times'][0])
    median_extra = [float(np.median(offs)) for offs in extra_offsets]

    by_mode: dict[str, dict] = {}
    for mode in modes:
        mode_data = [d for d in grp if d['mode'] == mode]
        if not mode_data:
            continue
        aligned = []
        for d in mode_data:
            t_fail = d['failure_times'][0]
            xs, rate = kernel_rate(d['steps'], x_max, N, tau)
            nf = _no_failure_rate(curves, d['count'], mode, x_max, N, tau)
            if nf is None:
                continue
            xs_nf, rate_nf = nf
            diff = np.array([
                float(np.interp(t_fail + dtt, xs, rate))
                - float(np.interp(t_fail + dtt, xs_nf, rate_nf))
                for dtt in xs_out
            ])
            smoothed = gaussian_filter1d(diff, sigma=diff_sigma / dt_out, mode='nearest')
            aligned.append(smoothed)
        if aligned:
            mean = np.stack(aligned).mean(axis=0)
            by_mode[mode] = {'runs': aligned, 'mean': mean}

    return {'xs_out': xs_out, 'by_mode': by_mode, 'median_extra': median_extra}


# ---------------------------------------------------------------------------
# Composite figure
# ---------------------------------------------------------------------------

_BENTON_CONDENSED = 'Benton Sans Condensed'

def _register_font(font_path: Path) -> str:
    """Register a TTF with matplotlib's font manager and return its family name."""
    import matplotlib.font_manager as fm
    fm.fontManager.addfont(str(font_path))
    prop = fm.FontProperties(fname=str(font_path))
    return prop.get_name()


def generate_composite(curves: list[dict],
                        figures_dir: Path,
                        tau: float = 8.0,
                        diff_sigma: float = 5.0,
                        t_before: float = 20.0,
                        t_after:  float = 80.0,
                        active_modes: list[str] | None = None,
                        shared_labels: bool = False,
                        title_font: str | None = None) -> None:
    """2×2 composite of all four failure-scenario panels with a shared legend."""
    _setup_rcparams()
    import matplotlib.pyplot as plt
    import matplotlib.ticker as mticker
    from matplotlib.lines import Line2D

    # Auto-register Benton Sans Condensed from the figures directory if requested
    if title_font and title_font == _BENTON_CONDENSED:
        font_file = figures_dir / 'benton-sans-cond-regular.ttf'
        if font_file.is_file():
            resolved_name = _register_font(font_file)
            title_font = resolved_name

    modes = active_modes if active_modes is not None else list(_MODES)
    figures_dir.mkdir(parents=True, exist_ok=True)

    # Pre-compute all panels
    panels = []
    for grp_key, grp_label in SCENARIOS:
        data = _compute_panel(curves, grp_key, modes, tau, diff_sigma, t_before, t_after)
        panels.append((grp_label, data))

    suffix = '_sharedlabels' if shared_labels else ''

    for fmt in ('png', 'eps', 'pdf'):
        fig, axes = plt.subplots(
            2, 2,
            figsize=(9.5, 6.2),
            gridspec_kw={'hspace': 0.52, 'wspace': 0.22 if shared_labels else 0.32},
        )
        ax_flat = [axes[0, 0], axes[0, 1], axes[1, 0], axes[1, 1]]

        for ax, (grp_label, data) in zip(ax_flat, panels):
            if data is None:
                ax.set_visible(False)
                continue

            xs_out      = data['xs_out']
            by_mode     = data['by_mode']
            median_extra= data['median_extra']

            for mode in modes:
                md = by_mode.get(mode)
                if md is None:
                    continue
                color = _COLORS[mode]

                r, g, b = mcolors.to_rgb(color)
                trace_color = (r * 0.18 + 0.82, g * 0.18 + 0.82, b * 0.18 + 0.82)
                for run_diff in md['runs']:
                    ax.plot(xs_out, run_diff * 6000,
                            color=color if fmt == 'png' else trace_color,
                            linewidth=0.4,
                            alpha=0.18 if fmt == 'png' else 1.0,
                            zorder=1)

                ax.plot(xs_out, md['mean'] * 6000,
                        color=color, linewidth=1.5, zorder=2)

            # Disruption markers
            ax.axvline(0, color='#888880', linewidth=0.9,
                       linestyle=':', alpha=0.8, zorder=3)
            for off in median_extra:
                if -t_before <= off <= t_after:
                    ax.axvline(off, color='#888880', linewidth=0.9,
                               linestyle=':', alpha=0.5, zorder=3)

            ax.axhline(0, color='#bbb', linewidth=0.7, linestyle='--')
            ax.set_xlim(-t_before, t_after)
            title_kwargs = dict(fontsize=15, fontweight='bold', pad=6)
            if title_font:
                title_kwargs['fontfamily'] = title_font
            ax.set_title(grp_label, **title_kwargs)
            ax.grid(axis='y', linewidth=0.4, color='#e1e0d9')

            if shared_labels:
                # Tick labels only on outer edges to avoid clutter
                ax.tick_params(
                    labelbottom=(ax in [axes[1, 0], axes[1, 1]]),
                    labelleft=(ax in [axes[0, 0], axes[1, 0]]),
                )
            else:
                ax.set_xlabel('Time relative to first failure (s)', labelpad=3)
                ax.set_ylabel('Rate vs. baseline\n(% prog./min)', labelpad=4)

        # Shared legend
        legend_handles = []
        for mode in modes:
            if any(data and mode in data['by_mode'] for _, data in panels):
                legend_handles.append(
                    Line2D([0], [0], color=_COLORS[mode], linewidth=1.8,
                           label=_MODE_LABELS.get(mode, mode))
                )
        legend_handles.append(
            Line2D([0], [0], color='#888880', linewidth=0.9, linestyle=':',
                   label='Disruption event')
        )

        if shared_labels:
            # Use subplots_adjust for precise control — tight_layout fights supxlabel
            fig.subplots_adjust(left=0.12, right=0.98, top=0.95,
                                bottom=0.26, hspace=0.50, wspace=0.15)
            fig.supylabel('Rate vs. baseline (% prog./min)', fontsize=14, x=0.01)
            # supxlabel sits in the band between axes bottom (0.26) and figure bottom (0.0)
            fig.supxlabel('Time relative to first failure (s)', fontsize=14, y=0.13)
            fig.legend(
                handles=legend_handles,
                loc='lower center',
                ncol=len(legend_handles),
                fontsize=11,
                frameon=False,
                bbox_to_anchor=(0.5, -0.01),  # below figure, captured by bbox_inches='tight'
            )
        else:
            fig.tight_layout(rect=[0, 0.07, 1, 1], pad=0.5)
            fig.legend(
                handles=legend_handles,
                loc='lower center',
                ncol=len(legend_handles),
                fontsize=11,
                frameon=False,
                bbox_to_anchor=(0.5, -0.01),
            )

        out = figures_dir / f'utilization_relative_composite{suffix}.{fmt}'
        dpi = 300 if fmt == 'png' else None
        fig.savefig(out, format=fmt, dpi=dpi, bbox_inches='tight')
        print(f'  saved {out}')
        plt.close(fig)


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--from-json', type=Path,
                    default=PROJECT_DIR / 'IC-DCPP' / 'figures' / 'utilization_curves.json',
                    help='Cached curves JSON from plot_utilization.py')
    ap.add_argument('--ft-json', type=Path, default=None,
                    help='Pre-enriched JSON with failure_times (saves re-reading bags)')
    ap.add_argument('--figures-dir', type=Path,
                    default=PROJECT_DIR / 'IC-DCPP' / 'figures',
                    help='Output directory for .png and .eps files')
    ap.add_argument('--results', type=Path,
                    default=PROJECT_DIR / 'results',
                    help='Results root (only used if --ft-json not supplied)')
    ap.add_argument('--tau', type=float, default=8.0,
                    help='Kernel memory window τ in seconds (default: 8)')
    ap.add_argument('--modes', nargs='+',
                    choices=list(_FRIENDLY), default=['powell', 'decentralized', 'cbba'],
                    metavar='MODE',
                    help='Modes to plot: hybrid, powell, decentralized, cbba '
                         '(default: powell decentralized cbba)')
    ap.add_argument('--shared-labels', action='store_true',
                    help='Single X/Y label for the whole grid instead of one per subplot')
    ap.add_argument('--title-font', type=str, default=None,
                    help='Font family for subplot titles (e.g. "Benton Sans Condensed")')
    args = ap.parse_args()
    active_modes = [_FRIENDLY[m] for m in args.modes]

    print(f'[composite] loading curves from {args.from_json}')
    curves = json.loads(args.from_json.read_text())
    print(f'[composite] {len(curves)} runs loaded')

    # Enrich with failure times
    ft_path = args.ft_json
    if ft_path and ft_path.is_file():
        print(f'[composite] loading failure times from {ft_path}')
        ft_data = json.loads(ft_path.read_text())
        ft_map  = {(d['group'], d['name']): d.get('failure_times', []) for d in ft_data}
        for c in curves:
            c['failure_times'] = ft_map.get((c['group'], c['name']), [])
    else:
        print('[composite] extracting failure times from bags …')
        sys.path.insert(0, str(PROJECT_DIR / 'metric_scripts'))
        from plot_utilization import enrich_with_failure_times
        enrich_with_failure_times(curves, args.results)

    n_enriched = sum(1 for c in curves if c.get('failure_times'))
    print(f'[composite] failure times available for {n_enriched} runs')

    print(f'[composite] generating composite figure (τ={args.tau}s) …')
    generate_composite(curves, args.figures_dir, tau=args.tau,
                       active_modes=active_modes,
                       shared_labels=args.shared_labels,
                       title_font=args.title_font)
    print('[composite] done')


if __name__ == '__main__':
    main()
