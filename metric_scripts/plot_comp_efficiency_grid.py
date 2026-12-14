#!/usr/bin/env python3
"""plot_comp_efficiency_grid.py -- paper Figure 5 (computation time), in the style of the
resilience figure (plot_resilience_absolute.py): one panel per fleet size, one colour per
method, and a strip under each panel that zooms on the auction.

  comp_efficiency_areas_grid.pdf/png   x = number of areas (median over arena sizes)
  comp_efficiency_arena_grid.pdf/png   x = arena side length 2*arena_half (median over areas)

Usage: python3 metric_scripts/plot_comp_efficiency_grid.py [--csv results/comp_efficiency_arena2_clean.csv] [--out DIR]
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import plot_comp_efficiency as ce  # noqa: E402
import plot_resilience_absolute as pr  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
MAP = {'centralized_planner': 'centralized', 'cbba': 'cbba', 'decentralized_auction': 'decentralized'}
ORDER = ('centralized_planner', 'cbba', 'decentralized_auction')
XSPEC = {
    'n_areas': dict(scale=1.0, label='Number of areas', ticks=[2, 4, 6, 8, 10]),
    'arena_half': dict(scale=2.0, label='Arena side length (m)', ticks=[10, 12, 16, 20]),
}


def _series(data, arch, nd, xf):
    rows = ce._aggregate_by_x([r for r in data[arch][nd] if r[xf] is not None], xf)
    return [r[xf] * XSPEC[xf]['scale'] for r in rows], [ce._centre(r, 'median') for r in rows]


def figure(data, xf, path: Path, legend: bool):
    plt = pr._setup()
    fig, axes = plt.subplots(2, 4, figsize=(7.2, 3.3 if legend else 3.0), sharex='col', sharey='row',
                             gridspec_kw=dict(height_ratios=[2.2, 1.0], hspace=0.12))
    zoom = [y for nd in (2, 3, 4, 5) for y in _series(data, 'decentralized_auction', nd, xf)[1]]
    zlo, zhi = min(zoom), max(zoom)
    zpad = max((zhi - zlo) * 0.15, 1.0)
    for j, nd in enumerate((2, 3, 4, 5)):
        ax, zx = axes[0][j], axes[1][j]
        for arch in ORDER:
            xs, ys = _series(data, arch, nd, xf)
            st = pr.STYLE[MAP[arch]]
            main = arch == 'decentralized_auction'
            ax.plot(xs, ys, color=st['color'], marker=st['marker'], ms=4.0 if main else 3.4,
                    lw=1.9 if main else 1.2, zorder=4 if main else 3, label=st['label'])
        # zoom strip under each panel: the auction alone (flat at ~205 ms on the main scale)
        xs, ys = _series(data, 'decentralized_auction', nd, xf)
        st = pr.STYLE['decentralized']
        zx.plot(xs, ys, color=st['color'], marker=st['marker'], ms=3.0, lw=1.4)
        zx.set_ylim(zlo - zpad, zhi + zpad)
        ax.set_title(f'$N = {nd}$ drones')
        zx.set_xticks(XSPEC[xf]['ticks'])
        zx.set_xlabel(XSPEC[xf]['label'], labelpad=1)
        ax.tick_params(labelbottom=False)
        for a_ in (ax, zx):
            a_.grid(axis='y', color='#ececec', lw=0.6)
            a_.set_axisbelow(True)
            a_.spines[['top', 'right']].set_visible(False)
        if j == 0:
            ax.set_ylabel('Time (ms)')
            zx.set_ylabel('Auction\n(zoom, ms)', fontsize=7.5)
        else:
            ax.tick_params(labelleft=False)
            zx.tick_params(labelleft=False)
    axes[0][0].set_ylim(bottom=0)
    axes[0][0].autoscale(axis='y')
    axes[0][0].set_ylim(bottom=0)
    if legend:
        h, lab = axes[0][0].get_legend_handles_labels()
        fig.legend(h, lab, loc='upper center', ncol=3, frameon=False, bbox_to_anchor=(0.5, 1.0))
        fig.subplots_adjust(left=0.10, right=0.995, bottom=0.14, top=0.84, wspace=0.12)
    else:
        fig.subplots_adjust(left=0.10, right=0.995, bottom=0.15, top=0.91, wspace=0.12)
    fig.savefig(path.with_suffix('.pdf'))
    fig.savefig(path.with_suffix('.png'), dpi=220)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--csv', type=Path, default=ROOT / 'results' / 'comp_efficiency_arena2_clean.csv')
    ap.add_argument('--out', type=Path, default=ROOT / 'results')
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    data = ce.load_csv(args.csv)
    figure(data, 'n_areas', args.out / 'comp_efficiency_areas_grid', legend=True)
    figure(data, 'arena_half', args.out / 'comp_efficiency_arena_grid', legend=False)


if __name__ == '__main__':
    main()
