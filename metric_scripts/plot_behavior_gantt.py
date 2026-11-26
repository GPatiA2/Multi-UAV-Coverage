#!/usr/bin/env python3
"""
Gantt chart of per-drone behavior activations from a rosbag.

Reads BehaviorStatus topics (GoTo, CollisionAvoidance, Takeoff, Land) and
CA mutual-exclusion lock events, and plots each as horizontal bars on a shared
time axis so it is easy to see which drone is moving and which holds the lock
at any given moment.

Usage:
    python3 metric_scripts/plot_behavior_gantt.py
    python3 metric_scripts/plot_behavior_gantt.py --bag /path/to/bag_dir
    python3 metric_scripts/plot_behavior_gantt.py --window 95 115
    python3 metric_scripts/plot_behavior_gantt.py --output gantt.png --eps
    python3 metric_scripts/plot_behavior_gantt.py --drones drone0 drone1
"""

import argparse
import sqlite3
import struct
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
import numpy as np

SCRIPT_DIR  = Path(__file__).parent
PROJECT_DIR = SCRIPT_DIR.parent

DEFAULT_BAG = PROJECT_DIR / 'rosbag/rosbags/rosbag2_real_reauction_2'
DEFAULT_OUT = PROJECT_DIR / 'behavior_gantt.png'

ALL_DRONES = ['drone0', 'drone1', 'drone2']

DRONE_COLORS = {
    'drone0': '#4b7ccc',
    'drone1': '#2db07a',
    'drone2': '#d68f25',
}

# (row label, topic suffix) — None suffix = synthetic (CA lock)
BEHAVIOR_ROWS = [
    ('GoTo',            'GoToBehavior/_behavior/behavior_status'),
    ('Traj. Coordination', 'CollisionAvoidanceBehavior/_behavior/behavior_status'),
    ('Takeoff',         'TakeoffBehavior/_behavior/behavior_status'),
    ('Hover',           None),
]

STATUS_RUNNING = 1
STATUS_PAUSED  = 2

# -------------------------------------------------------------------
# CDR parsers
# -------------------------------------------------------------------

def parse_behavior_status(data: bytes) -> int:
    # CDR header (4 bytes) + int32 status (4 bytes) = 8 bytes total
    return struct.unpack_from('<i', data, 4)[0]


def _align4(n: int) -> int:
    return n + (-n % 4)


def _read_str(data: bytes, o: int) -> tuple[str, int]:
    slen = struct.unpack_from('<I', data, o)[0]
    s = data[o + 4: o + 4 + slen].rstrip(b'\x00').decode('utf-8', errors='replace')
    return s, _align4(o + 4 + slen)


def parse_ca_lock_sender(data: bytes) -> str:
    # LocalGenericMessage: CDR(4) + uint32(4) + string sender + ...
    o = 4 + 4
    sender, _ = _read_str(data, o)
    return sender


# -------------------------------------------------------------------
# Interval helpers
# -------------------------------------------------------------------

def status_to_intervals(
    rows: list[tuple[float, int]],
    include_paused: bool = False,
) -> list[tuple[float, float]]:
    """Convert a (timestamp, status) stream into [(t_start, t_end)] spans."""
    active = {STATUS_RUNNING}
    if include_paused:
        active.add(STATUS_PAUSED)
    intervals: list[tuple[float, float]] = []
    start: float | None = None
    for t, s in rows:
        if s in active and start is None:
            start = t
        elif s not in active and start is not None:
            intervals.append((start, t))
            start = None
    if start is not None and rows:
        intervals.append((start, rows[-1][0]))
    return intervals


def merge_intervals(ivs: list[tuple[float, float]], gap: float = 0.05) -> list[tuple[float, float]]:
    out: list[list[float]] = []
    for s, e in sorted(ivs):
        if out and s <= out[-1][1] + gap:
            out[-1][1] = max(out[-1][1], e)
        else:
            out.append([s, e])
    return [(s, e) for s, e in out]


# -------------------------------------------------------------------
# Bag reader
# -------------------------------------------------------------------

def read_bag(
    bag_path: Path,
    drones: list[str],
) -> tuple[float, dict, dict]:
    """
    Returns:
        t0                  — absolute time of the first message (seconds)
        behavior_intervals  — {(drone, label): [(t_start, t_end), ...]}
        ca_lock_intervals   — {drone: [(t_start, t_end), ...]}
    """
    dbs = list(bag_path.glob('*.db3'))
    if not dbs:
        raise FileNotFoundError(f'No .db3 file in {bag_path}')
    conn = sqlite3.connect(str(dbs[0]))
    cur = conn.cursor()

    cur.execute("SELECT id, name FROM topics")
    topic_ids = {name: tid for tid, name in cur.fetchall()}

    cur.execute("SELECT MIN(timestamp) FROM messages")
    t0 = cur.fetchone()[0] * 1e-9

    # ---- behavior status intervals ----
    behavior_intervals: dict[tuple[str, str], list[tuple[float, float]]] = {}
    for drone in drones:
        for label, suffix in BEHAVIOR_ROWS:
            if suffix is None:
                continue
            tn = f'/{drone}/{suffix}'
            if tn not in topic_ids:
                continue
            tid = topic_ids[tn]
            cur.execute(
                "SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp",
                (tid,),
            )
            rows = [
                (ts_ns * 1e-9 - t0, parse_behavior_status(bytes(raw)))
                for ts_ns, raw in cur.fetchall()
            ]
            if rows:
                ivs = status_to_intervals(rows)
                if ivs:
                    behavior_intervals[(drone, label)] = ivs

    # ---- CA lock intervals ----
    # A drone holds the lock from when it receives its last ca_lock_grant_in
    # (in a burst) until others see ca_lock_release_in with that drone as sender.
    grant_by_receiver: dict[str, list[float]] = {d: [] for d in drones}
    release_by_sender: dict[str, list[float]] = {d: [] for d in drones}

    for drone in drones:
        tn_g = f'/{drone}/ca_lock_grant_in'
        if tn_g in topic_ids:
            cur.execute(
                "SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp",
                (topic_ids[tn_g],),
            )
            for ts_ns, _ in cur.fetchall():
                grant_by_receiver[drone].append(ts_ns * 1e-9 - t0)

        tn_r = f'/{drone}/ca_lock_release_in'
        if tn_r in topic_ids:
            cur.execute(
                "SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp",
                (topic_ids[tn_r],),
            )
            for ts_ns, raw in cur.fetchall():
                try:
                    sender = parse_ca_lock_sender(bytes(raw))
                    if sender in release_by_sender:
                        release_by_sender[sender].append(ts_ns * 1e-9 - t0)
                except Exception:
                    pass

    ca_lock_intervals: dict[str, list[tuple[float, float]]] = {}
    GRANT_TOL = 0.20
    for drone in drones:
        grants = sorted(grant_by_receiver[drone])
        releases = sorted(release_by_sender[drone])
        raw_ivs: list[tuple[float, float]] = []
        i = 0
        while i < len(grants):
            # absorb burst: grants within GRANT_TOL of each other for same drone
            burst_end = grants[i]
            j = i + 1
            while j < len(grants) and grants[j] - burst_end < GRANT_TOL:
                burst_end = grants[j]
                j += 1
            acquire_t = burst_end

            # next release that follows this acquisition
            later_releases = [r for r in releases if r > acquire_t - 0.05]
            release_t = min(later_releases) if later_releases else acquire_t + 2.5
            raw_ivs.append((acquire_t, release_t))
            i = j
        ca_lock_intervals[drone] = merge_intervals(raw_ivs)

    # ---- clip everything at landed time ----
    # A drone is "landed" at the end of its last Land interval; nothing after
    # that should be drawn (BehaviorStatus keeps publishing IDLE states, and
    # the CA lock protocol continues for the still-flying peers — all noise).
    for drone in drones:
        land_ivs = behavior_intervals.get((drone, 'Land'), [])
        if not land_ivs:
            continue
        landed_at = max(e for _, e in land_ivs)

        for key in list(behavior_intervals.keys()):
            if key[0] != drone or key[1] == 'Land':
                continue
            clipped = [(s, min(e, landed_at)) for s, e in behavior_intervals[key] if s < landed_at]
            if clipped:
                behavior_intervals[key] = clipped
            else:
                del behavior_intervals[key]

        ca_lock_intervals[drone] = [
            (s, min(e, landed_at))
            for s, e in ca_lock_intervals.get(drone, [])
            if s < landed_at
        ]

    conn.close()
    return t0, behavior_intervals, ca_lock_intervals


# -------------------------------------------------------------------
# Figure
# -------------------------------------------------------------------

def make_figure(
    behavior_intervals: dict,
    ca_lock_intervals:  dict,
    drones:             list[str],
    t_window:           tuple[float, float] | None,
    figsize:            tuple[float, float],
    vlines:             list[tuple[float, str]] | None = None,
) -> plt.Figure:
    plt.rcParams.update({
        'font.family':    'sans-serif',
        'font.size':      16,
        'axes.linewidth': 0.5,
        'pdf.fonttype':   42,
        'ps.fonttype':    42,
    })

    fig, ax = plt.subplots(figsize=figsize)

    # ---- layout constants ----
    BAR_H    = 0.55   # height of each behavior bar
    ROW_GAP  = 0.30   # gap between rows within a drone group
    DRONE_GAP = 0.42  # extra gap between drone groups
    ROW_STEP = BAR_H + ROW_GAP
    GROUP_H  = len(BEHAVIOR_ROWS) * ROW_STEP + DRONE_GAP

    # Row alpha per behavior label
    ROW_ALPHA = {
        'GoTo':         0.90,
        'Traj. Coordination': 0.65,
        'Takeoff':      0.55,
        'Hover':        0.40,
        'Land':         0.45,
    }
    # CA lock uses its own color regardless of drone
    CA_LOCK_COLOR = '#8b5cf6'

    yticks: list[float] = []
    yticklabels: list[str] = []

    for di, drone in enumerate(drones):
        group_base = di * GROUP_H

        for ri, (label, _) in enumerate(BEHAVIOR_ROWS):
            y_center = group_base + ri * ROW_STEP
            y_bar    = y_center - BAR_H / 2

            yticks.append(y_center)
            yticklabels.append(label)

            if label == 'Hover':
                takeoff_ivs = behavior_intervals.get((drone, 'Takeoff'), [])
                goto_ivs    = behavior_intervals.get((drone, 'GoTo'), [])
                traj_ivs    = behavior_intervals.get((drone, 'Traj. Coordination'), [])
                takeoff_end = max((e for _, e in takeoff_ivs), default=None)
                first_act   = min(
                    [s for s, _ in goto_ivs] + [s for s, _ in traj_ivs],
                    default=None,
                )
                if takeoff_end is not None and first_act is not None and first_act > takeoff_end:
                    ivs = [(takeoff_end, first_act)]
                else:
                    ivs = []
            else:
                ivs = behavior_intervals.get((drone, label), [])
            color = DRONE_COLORS.get(drone, '#888888')

            if not ivs:
                continue

            alpha = ROW_ALPHA.get(label, 0.80)
            xranges = [(s, e - s) for s, e in ivs if e > s]
            ax.broken_barh(xranges, (y_bar, BAR_H),
                           facecolors=color, edgecolors='none', alpha=alpha)

            # Overlay hatched stripes for Lock Held sub-intervals
            if label == 'Traj. Coordination':
                lock_ivs = ca_lock_intervals.get(drone, [])
                lock_ranges = [(s, e - s) for s, e in lock_ivs if e > s]
                if lock_ranges:
                    ax.broken_barh(lock_ranges, (y_bar, BAR_H),
                                   facecolors='none', edgecolors='white',
                                   hatch='////', linewidth=0, alpha=0.7)

        # Drone label: for di==0, sits just above the first row;
        # for di>0, sits on the separator line (same y) so label and line align.
        # spacing = gap between separator line and the neighbouring group's first row
        # (equals half the inter-group distance minus the last row's offset)
        spacing = (GROUP_H - (len(BEHAVIOR_ROWS) - 1) * ROW_STEP) / 2
        if di > 0:
            prev_last = (di - 1) * GROUP_H + (len(BEHAVIOR_ROWS) - 1) * ROW_STEP
            sep_y   = (prev_last + group_base) / 2
            label_y = sep_y
            ax.axhline(sep_y, color='#cccccc', linewidth=0.6, linestyle='--')
        else:
            label_y = group_base - spacing  # same gap above di=0's first row
        ax.text(
            -0.01, label_y, drone,
            transform=ax.get_yaxis_transform(),
            ha='right', va='center',
            fontsize=16, fontweight='bold',
            color=DRONE_COLORS.get(drone, '#444444'),
        )

    # ---- axes ----
    # y-axis is inverted so drone0 (lowest group_base) appears at the top,
    # and within each group GoTo appears above Land — conventional Gantt order.
    # Clamp bottom to just after the last row's bar so there is no empty space.
    last_row_center = (len(drones) - 1) * GROUP_H + (len(BEHAVIOR_ROWS) - 1) * ROW_STEP
    total_h    = last_row_center + BAR_H / 2 + ROW_GAP * 0.6
    spacing    = (GROUP_H - (len(BEHAVIOR_ROWS) - 1) * ROW_STEP) / 2
    top_margin = spacing + 0.1      # room for the first drone's label (matches inter-group gap)
    ax.set_xlim(t_window or (0, None))
    ax.set_ylim(total_h, -top_margin)   # inverted: large y at top → small y appears at top
    ax.set_yticks(yticks)
    ax.set_yticklabels(yticklabels, fontsize=14)
    ax.set_xlabel('Time (s)', fontsize=16)
    ax.grid(axis='x', color='#e0e0e0', linewidth=0.5, zorder=0)
    ax.set_axisbelow(True)

    # Remove cluttered spines
    for spine in ('top', 'right', 'left'):
        ax.spines[spine].set_visible(False)
    ax.tick_params(axis='y', length=0, pad=4)

    # ---- legend ----
    legend_handles = []
    for drone in drones:
        c = DRONE_COLORS.get(drone, '#888888')
        legend_handles.append(mpatches.Patch(color=c, alpha=0.85, label=drone))
    # Stripe legend proxy: a two-layer swatch — solid base then white-hatch overlay —
    # matching the visual appearance of the lock-held segments on the bars.
    from matplotlib.patches import Patch
    from matplotlib.legend_handler import HandlerPatch
    import matplotlib.patches as mpa

    class _StripeHandler(HandlerPatch):
        def create_artists(self, legend, orig_handle, xdescent, ydescent, width, height, fontsize, trans):
            artists = super().create_artists(legend, orig_handle, xdescent, ydescent, width, height, fontsize, trans)
            hatch = mpa.Rectangle(
                (xdescent, ydescent), width, height,
                facecolor='none', edgecolor='white',
                hatch='////', linewidth=0.8,
                transform=trans,
            )
            artists.append(hatch)
            return artists

    stripe_patch = mpatches.Patch(facecolor='#777777', edgecolor='none', label='Lock Held')
    legend_handles.append(stripe_patch)
    handler_map_extra = {stripe_patch: _StripeHandler()}
    ax.legend(
        handles=legend_handles,
        loc='lower right',
        fontsize=14,
        framealpha=0.85,
        borderpad=0.6,
        handlelength=1.4,
        handler_map=handler_map_extra,
    )

    # ---- auto grey line at drone2 Traj. Coordination start ----
    traj_coord_ivs = behavior_intervals.get(('drone2', 'Traj. Coordination'), [])
    if traj_coord_ivs:
        t_tc_start = min(s for s, _ in traj_coord_ivs)
        ax.axvline(t_tc_start, color='#888888', linewidth=1.2, linestyle='--', zorder=4)

    # ---- vertical event markers ----
    if vlines:
        for t_mark, label in vlines:
            ax.axvline(t_mark, color='#ef4444', linewidth=1.0, linestyle=':', zorder=5)
            ax.text(
                t_mark + 0.3, ax.get_ylim()[0],   # just inside top of inverted axis
                label,
                fontsize=7, color='#ef4444',
                va='top', ha='left', rotation=0,
                zorder=6,
            )

    fig.tight_layout(pad=0.8)
    return fig


# -------------------------------------------------------------------
# Entry point
# -------------------------------------------------------------------

def main() -> None:
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    ap.add_argument('--bag',    type=Path, default=DEFAULT_BAG,
                    help='Rosbag directory (default: %(default)s)')
    ap.add_argument('--output', type=Path, default=DEFAULT_OUT,
                    help='Output PNG path (default: %(default)s)')
    ap.add_argument('--eps',    action='store_true',
                    help='Also export an EPS file')
    ap.add_argument('--drones', nargs='+', default=ALL_DRONES,
                    metavar='DRONE',
                    help='Drones to include (default: %(default)s)')
    ap.add_argument('--window', nargs=2, type=float, metavar=('T_START', 'T_END'),
                    default=None,
                    help='Zoom to a time window in seconds (relative to bag start)')
    ap.add_argument('--width',  type=float, default=12.0,
                    help='Figure width in inches (default: %(default)s)')
    ap.add_argument('--height', type=float, default=None,
                    help='Figure height in inches (auto if omitted)')
    ap.add_argument('--vline', nargs='+', action='append', metavar=('T', 'LABEL'),
                    default=None,
                    help='Add a vertical marker: --vline 103.2 "closest approach"')
    args = ap.parse_args()

    if not args.bag.is_dir():
        print(f'[error] bag directory not found: {args.bag}', file=sys.stderr)
        sys.exit(1)

    drones = args.drones
    for d in drones:
        if d not in ALL_DRONES:
            print(f'[warn] unknown drone {d!r}, skipping', file=sys.stderr)
    drones = [d for d in drones if d in ALL_DRONES]
    if not drones:
        print('[error] no valid drones specified', file=sys.stderr)
        sys.exit(1)

    print(f'[gantt] reading bag: {args.bag}')
    t0, behavior_intervals, ca_lock_intervals = read_bag(args.bag, drones)

    n_beh = sum(1 for (d, _), ivs in behavior_intervals.items() if d in drones)
    n_lock = sum(len(ivs) for d, ivs in ca_lock_intervals.items() if d in drones)
    print(f'[gantt] {n_beh} behavior streams, {n_lock} CA lock intervals')

    auto_h = max(3.5, len(drones) * (len(BEHAVIOR_ROWS) * 0.55 + 0.9) + 0.8)
    figsize = (args.width, args.height or auto_h)

    vlines = None
    if args.vline:
        vlines = []
        for parts in args.vline:
            t_mark = float(parts[0])
            label  = ' '.join(parts[1:]) if len(parts) > 1 else ''
            vlines.append((t_mark, label))

    fig = make_figure(
        behavior_intervals = behavior_intervals,
        ca_lock_intervals  = ca_lock_intervals,
        drones             = drones,
        t_window           = tuple(args.window) if args.window else None,
        figsize            = figsize,
        vlines             = vlines,
    )

    args.output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.output, dpi=200, bbox_inches='tight')
    print(f'[gantt] saved → {args.output}')

    if args.eps:
        eps_path = args.output.with_suffix('.eps')
        fig.savefig(eps_path, format='eps', bbox_inches='tight')
        print(f'[gantt] saved → {eps_path}')

    plt.close(fig)


if __name__ == '__main__':
    main()
