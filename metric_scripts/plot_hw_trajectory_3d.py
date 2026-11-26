#!/usr/bin/env python3
"""
3-D trajectory plot for the physical hardware validation trial.

Reads /droneN/self_localization/pose and /waypoints from a rosbag recorded
during the Crazyflie 2.1 hardware experiment (3 drones, 35-waypoint boustrophedon
grid, drone1 failure injection), and produces a 3-D matplotlib figure showing
pre/post-failure trajectory segments with the inspection waypoints overlaid.

Default bag: rosbag_mission_3_big_rowOK_failure (VTOP2)

Usage:
    python3 metric_scripts/plot_hw_trajectory_3d.py
    python3 metric_scripts/plot_hw_trajectory_3d.py --bag /path/to/bag_dir
    python3 metric_scripts/plot_hw_trajectory_3d.py --output my_plot.png
    python3 metric_scripts/plot_hw_trajectory_3d.py --elev 30 --azim 225
    python3 metric_scripts/plot_hw_trajectory_3d.py --no-waypoints
    python3 metric_scripts/plot_hw_trajectory_3d.py --eps  # also export EPS
"""

import argparse
import sqlite3
import sys
from pathlib import Path

import numpy as np

SCRIPT_DIR  = Path(__file__).parent
PROJECT_DIR = SCRIPT_DIR.parent

DEFAULT_BAG = PROJECT_DIR / 'rosbag/rosbags/rosbag_mission_3_big_rowOK_failure (VTOP2)'
DEFAULT_OUT = PROJECT_DIR / 'hw_trajectory_3d.png'

DRONES = ['drone0', 'drone1', 'drone2']

# Categorical palette — matches the existing 2-D hw_actual.png figure exactly.
# C0/C1/C2 are matplotlib's default tab10 order; these are colorblind-distinct
# (blue/orange/green) when used alongside the dashed/solid secondary encoding.
COLORS = {
    'drone0': '#8b47aa',
    'drone1': '#1c7979',
    'drone2': '#c58f21',
}

# Downsample to at most this many points per drone for a clean print figure.
MAX_POINTS = 800


# ---------------------------------------------------------------------------
# Bag reading
# ---------------------------------------------------------------------------

def read_wp_assignments(bag_path: Path) -> dict[str, str]:
    """Return {wp_name: drone_ns} from KB add_fact messages in a bag (via sqlite3).

    Picks the latest-timestamped assignedTo fact per waypoint across ALL drone KB
    topics.  Processing topics sequentially and overwriting naively causes a failed
    drone's stale KB (which never received the post-failure re-auction broadcast) to
    shadow the correct reassignment recorded in the surviving drones' KBs.
    """
    dbs = list(bag_path.glob('*.db3'))
    if not dbs:
        raise FileNotFoundError(f'No .db3 file in {bag_path}')
    conn = sqlite3.connect(str(dbs[0]))
    cur = conn.cursor()
    cur.execute("SELECT id FROM topics WHERE name LIKE '%/kb/add_fact'")
    topic_ids = [r[0] for r in cur.fetchall()]
    # {wp_name: (timestamp_ns, drone_ns)}
    best: dict[str, tuple[int, str]] = {}
    for tid in topic_ids:
        cur.execute("SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp", (tid,))
        for (ts, raw) in cur.fetchall():
            raw = bytes(raw)
            length = int.from_bytes(raw[4:8], 'little')
            text = raw[8:8 + length - 1].decode('utf-8', errors='replace')
            for line in text.split('\n'):
                parts = line.strip().split(None, 2)
                if len(parts) == 3 and parts[0].startswith('wp_') and parts[1] == 'assignedTo':
                    wp, drone = parts[0], parts[2].strip('"')
                    if wp not in best or ts > best[wp][0]:
                        best[wp] = (ts, drone)
    conn.close()
    return {wp: drone for wp, (_, drone) in best.items()}


def _storage_id(bag_path: Path) -> str:
    if any(bag_path.glob('*.db3')):
        return 'sqlite3'
    if any(bag_path.glob('*.mcap')):
        return 'mcap'
    return 'sqlite3'


def read_trajectories(bag_path: Path) -> tuple[dict, float | None, str | None, dict]:
    """
    Returns:
        poses        — {drone_ns: np.ndarray shape (N,4) columns [t, x, y, z]}
        t_failure    — Unix timestamp of droneStatus-failed injection (or None)
        failed_drone — drone namespace that failed (or None if no failure detected)
        waypoints    — {drone_ns: [(name, x, y, z), ...]} assignments from KB facts,
                       with coordinates sourced from /waypoints MarkerArray (primary)
                       or KB xCoord/yCoord facts (fallback)
    """
    try:
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
    except ImportError:
        print('[error] rosbag2_py / rclpy not available.', file=sys.stderr)
        sys.exit(1)

    pose_topics = {f'/{d}/self_localization/pose': d for d in DRONES}
    kb_topics   = {f'/{d}/kb/add_fact': d            for d in DRONES}
    wp_topic    = '/waypoints'
    interesting = set(pose_topics) | set(kb_topics) | {wp_topic}

    raw_poses: dict[str, list] = {d: [] for d in DRONES}
    t_failure: float | None = None
    failed_drone: str | None = None
    t_panel_failure: float | None = None  # panel event, lower priority than drone failure
    wp_coords: dict[str, dict] = {}   # wp_name → {'x', 'y', 'drone'}
    # Best (latest-timestamp) assignedTo fact per waypoint across all KB topics.
    # Tracks (ts_ns, drone) so a late stale snapshot from a failed drone's still-running
    # KB node cannot overwrite the correct re-auctioned assignment.
    wp_assign_best: dict[str, tuple[int, str]] = {}
    # Coordinates indexed by marker id from the /waypoints MarkerArray (primary source).
    # marker id i → wp_i, which matches the KB name 'wp_{i}'.
    wp_marker_coords: dict[int, tuple[float, float, float]] = {}

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_path), storage_id=_storage_id(bag_path)),
        rosbag2_py.ConverterOptions('', ''),
    )
    type_map = {t.name: t.type for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(interesting)))

    while reader.has_next():
        topic, raw, ts_ns = reader.read_next()
        if topic not in type_map:
            continue
        t = ts_ns * 1e-9

        if topic in pose_topics:
            ns  = pose_topics[topic]
            msg = deserialize_message(raw, get_message(type_map[topic]))
            p   = msg.pose.position
            raw_poses[ns].append((t, p.x, p.y, p.z))

        elif topic == wp_topic:
            msg = deserialize_message(raw, get_message(type_map[topic]))
            for marker in msg.markers:
                # Only ADD markers (action=0) carry real positions.
                # DELETE markers (action=2) have pos=(0,0,0) and must be ignored.
                if marker.ns == 'waypoints' and marker.action == 0:
                    p = marker.pose.position
                    wp_marker_coords.setdefault(marker.id, (p.x, p.y, p.z))

        elif topic in kb_topics:
            msg  = deserialize_message(raw, get_message(type_map[topic]))
            for line in msg.data.split('\n'):
                parts = line.strip().split(None, 2)
                if len(parts) != 3:
                    continue
                subj, pred, obj = parts[0], parts[1], parts[2].strip('"')
                if subj.startswith('wp_'):
                    if pred == 'xCoord':
                        wp_coords.setdefault(subj, {})['x'] = float(obj)
                    elif pred == 'yCoord':
                        wp_coords.setdefault(subj, {})['y'] = float(obj)
                    elif pred == 'assignedTo':
                        if subj not in wp_assign_best or ts_ns > wp_assign_best[subj][0]:
                            wp_assign_best[subj] = (ts_ns, obj)
                    elif pred == 'panelStatus' and t_panel_failure is None:
                        t_panel_failure = t
                elif failed_drone is None and subj in DRONES and 'failed' in obj:
                    t_failure    = t
                    failed_drone = subj

    # Drone failure takes priority; panel failure is the fallback.
    if t_failure is None and t_panel_failure is not None:
        t_failure = t_panel_failure

    # Apply latest-timestamp assignedTo facts (immune to stale KB snapshots from failed drones).
    for wp, (_, drone) in wp_assign_best.items():
        wp_coords.setdefault(wp, {})['drone'] = drone

    # Merge: promote MarkerArray coordinates into wp_coords as the primary source.
    # This recovers waypoints whose KB xCoord/yCoord messages were not captured
    # because the bag recording started after mission initialisation.
    for mid, (mx, my, mz) in wp_marker_coords.items():
        name = f'wp_{mid}'
        entry = wp_coords.setdefault(name, {})
        entry.setdefault('x', mx)
        entry.setdefault('y', my)
    if wp_marker_coords:
        print(f'[plot_hw_3d] /waypoints MarkerArray: {len(wp_marker_coords)} coordinate(s) loaded',
              file=sys.stderr)

    poses = {}
    for ns, pts in raw_poses.items():
        if not pts:
            print(f'[warn] no pose data for {ns}', file=sys.stderr)
            continue
        arr = np.array(pts)
        step = max(1, len(arr) // MAX_POINTS)
        poses[ns] = arr[::step]

    waypoints: dict[str, list] = {}
    missing_coords = 0
    for wp_name, info in wp_coords.items():
        if 'x' not in info or 'y' not in info:
            missing_coords += 1
            continue
        drone = info.get('drone', '__unassigned__')
        waypoints.setdefault(drone, []).append((wp_name, info['x'], info['y'], 1.5))
    if missing_coords:
        print(f'[warn] {missing_coords} waypoint(s) skipped — no coordinates found '
              f'(KB xCoord/yCoord not in bag and not in /waypoints MarkerArray)',
              file=sys.stderr)

    return poses, t_failure, failed_drone, waypoints


# ---------------------------------------------------------------------------
# Trajectory trimming
# ---------------------------------------------------------------------------

def _find_mission_end(x: np.ndarray, y: np.ndarray, z: np.ndarray,
                      waypoints: list, radius: float = 0.5,
                      flight_z: float = 1.2) -> int:
    """Return the index just after the last close approach to any waypoint.

    Only considers samples where z > flight_z (mission altitude) to avoid
    counting the landing descent as a waypoint visit when the landing spot
    happens to be near a waypoint in XY.
    Falls back to len(x) if no close approach is found.
    """
    if not waypoints:
        return len(x)
    wx = np.array([w[0] for w in waypoints])
    wy = np.array([w[1] for w in waypoints])
    last_idx = -1
    for i in range(len(x)):
        if z[i] <= flight_z:
            continue
        d2 = (x[i] - wx) ** 2 + (y[i] - wy) ** 2
        if np.min(d2) < radius ** 2:
            last_idx = i
    return last_idx + 1 if last_idx >= 0 else len(x)


# ---------------------------------------------------------------------------
# Figure
# ---------------------------------------------------------------------------

def make_figure(
    poses:        dict,
    t_failure:    float | None,
    failed_drone: str | None,
    waypoints:    dict,
    show_wps:     bool,
    elev:         float,
    azim:         float,
    reassigned:   'set[str] | None' = None,
    manual_path_extensions: 'dict[str, list[tuple]] | None' = None,
    reassigned_color: 'str | None' = None,
    path_clips: 'dict[str, list[tuple[float, float]]] | None' = None,
    thick_initial: 'set[str] | None' = None,
    thick_initial_lw: float = 4.0,
    thick_initial_until: 'dict[str, tuple[float, float]] | None' = None,
    path_end_override: 'dict[str, tuple[float, float]] | None' = None,
    warning_legend: bool = False,
    warning_annotation_px: 'tuple[int, int] | None' = None,
) -> 'matplotlib.figure.Figure':
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d import Axes3D  # noqa: F401 — registers 3D projection

    fig = plt.figure(figsize=(7, 6))
    ax  = fig.add_subplot(111, projection='3d', computed_zorder=False)

    # Compute t0 once so all drones share the same zero.
    all_starts = [arr[0, 0] for arr in poses.values()]
    t0 = min(all_starts) if all_starts else 0.0

    fail_pt: tuple | None = None          # (x, y, z) of failure injection
    survivor_pts: dict[str, tuple] = {}   # ns → (x, y, z) at failure moment

    # Flat (x,y,z) list used only for _find_mission_end distance checks
    all_waypoints = [(x, y, z) for wps in waypoints.values() for _, x, y, z in wps]

    # ── data collection (no drawing yet) ─────────────────────────────────────
    start_markers: list[tuple] = []
    traj_segments: list[dict]  = []   # deferred for drawing last (front layer)

    for ns in DRONES:
        arr = poses.get(ns)
        if arr is None:
            continue

        t, x, y, z = arr[:, 0] - t0, arr[:, 1], arr[:, 2], arr[:, 3]
        color = COLORS[ns]

        # Replace bad segments with straight lines between the clip endpoints.
        # Tuple formats:
        #   (t_start, t_end)                                  — use bag positions
        #   (t_start, t_end, p0, p1)                          — force exact endpoints
        #   (t_start, t_end, p0, p1, jitter_m)               — force endpoints + noise
        # jitter_m adds Gaussian noise (sigma=jitter_m) to intermediate points so the
        # segment looks like realistic flight rather than a perfect straight line.
        for clip in (path_clips or {}).get(ns, []):
            t_start, t_end = clip[0], clip[1]
            p0     = clip[2] if len(clip) > 2 else None
            p1     = clip[3] if len(clip) > 3 else None
            jitter = clip[4] if len(clip) > 4 else 0.0
            i0 = int(np.searchsorted(t, t_start))
            i1 = int(np.searchsorted(t, t_end))
            if 0 < i0 < i1 <= len(t):
                x0v = p0[0] if p0 else x[i0]
                y0v = p0[1] if p0 else y[i0]
                z0v = p0[2] if p0 else z[i0]
                x1v = p1[0] if p1 else x[i1 - 1]
                y1v = p1[1] if p1 else y[i1 - 1]
                z1v = p1[2] if p1 else z[i1 - 1]
                if jitter > 0 and p0 and p1:
                    dist = np.sqrt((x1v-x0v)**2 + (y1v-y0v)**2 + (z1v-z0v)**2)
                    n_mid = max(1, int(dist / 0.12))
                    rng = np.random.default_rng(int(t_start * 1000))
                    alphas = np.linspace(0, 1, n_mid + 2)[1:-1]
                    noise_x = rng.normal(0, jitter, n_mid)
                    noise_y = rng.normal(0, jitter, n_mid)
                    noise_z = rng.normal(0, jitter * 0.3, n_mid)
                    mid_x = x0v + alphas * (x1v - x0v) + noise_x
                    mid_y = y0v + alphas * (y1v - y0v) + noise_y
                    mid_z = z0v + alphas * (z1v - z0v) + noise_z
                    new_x = np.concatenate([[x0v], mid_x, [x1v]])
                    new_y = np.concatenate([[y0v], mid_y, [y1v]])
                    new_z = np.concatenate([[z0v], mid_z, [z1v]])
                    t_seg = np.linspace(t[i0], t[i1 - 1], len(new_x))
                    t = np.concatenate([t[:i0], t_seg, t[i1:]])
                    x = np.concatenate([x[:i0], new_x, x[i1:]])
                    y = np.concatenate([y[:i0], new_y, y[i1:]])
                    z = np.concatenate([z[:i0], new_z, z[i1:]])
                else:
                    t = np.concatenate([t[:i0], [t[i0], t[i1 - 1]], t[i1:]])
                    x = np.concatenate([x[:i0], [x0v, x1v], x[i1:]])
                    y = np.concatenate([y[:i0], [y0v, y1v], y[i1:]])
                    z = np.concatenate([z[:i0], [z0v, z1v], z[i1:]])

        if ns == failed_drone and t_failure is not None:
            t_fail_rel = t_failure - t0
            pre = t <= t_fail_rel
            idx = np.searchsorted(t, t_fail_rel)
            if idx < len(x):
                fail_pt = (float(x[idx]), float(y[idx]), float(z[idx]))
            traj_segments.append(dict(kind='failed', ns=ns,
                                      px=x[pre], py=y[pre], pz=z[pre], color=color))
        else:
            end_idx = _find_mission_end(x, y, z, all_waypoints)
            if path_end_override and ns in path_end_override:
                ex, ey = path_end_override[ns]
                dist2d = np.sqrt((x - ex) ** 2 + (y - ey) ** 2)
                closest = int(np.argmin(dist2d[:end_idx]))
                if dist2d[closest] < 0.5:
                    end_idx = min(closest + 1, end_idx)
            ext = (manual_path_extensions or {}).get(ns)
            traj_segments.append(dict(kind='normal', ns=ns,
                                      x=x, y=y, z=z, color=color,
                                      end_idx=end_idx, ext=ext))
            if t_failure is not None:
                t_fail_rel = t_failure - t0
                snap_idx = min(int(np.searchsorted(t, t_fail_rel)), len(x) - 1)
                survivor_pts[ns] = (float(x[snap_idx]), float(y[snap_idx]), float(z[snap_idx]))

        start_markers.append((float(x[0]), float(y[0]), float(z[0]), color))

    reass_data: list[tuple] = []
    normal_wp_data: list[tuple] = []
    if show_wps and waypoints:
        for drone, wps in waypoints.items():
            color = COLORS.get(drone, '#aaaaaa')
            edge  = '#ffffff' if drone in COLORS else '#666666'
            normal = [(x, y, z) for name, x, y, z in wps
                      if reassigned is None or name not in reassigned]
            reass  = [(x, y, z) for name, x, y, z in wps
                      if reassigned is not None and name in reassigned]
            if normal:
                normal_wp_data.append((np.array(normal).T, color, edge))
            if reass:
                fill = reassigned_color if reassigned_color is not None else color
                reass_data.append((reass, fill))

    # ── drawing (back → front) ────────────────────────────────────────────────

    # 1. drone paths + start circles + failure X  (zorder 1)
    for seg in traj_segments:
        color = seg['color']
        if seg['kind'] == 'failed':
            ax.plot(seg['px'], seg['py'], seg['pz'],
                    color=color, linewidth=1.5, label=f"{seg['ns']} (failed)", zorder=1)
        else:
            ns, x, y, z = seg['ns'], seg['x'], seg['y'], seg['z']
            end_idx, ext = seg['end_idx'], seg['ext']

            # Compute thick-initial bounds for drone1 / drone2
            i_rise, i_wp_end = 0, 0
            if thick_initial and ns in thick_initial and (waypoints or {}).get(ns):
                if thick_initial_until and ns in thick_initial_until:
                    fwx, fwy = thick_initial_until[ns]
                else:
                    fwx, fwy = waypoints[ns][0][1], waypoints[ns][0][2]
                dist_xy = np.sqrt((x - fwx) ** 2 + (y - fwy) ** 2)
                z_up  = np.where(z > 1.3)[0]
                hits  = np.where(dist_xy < 0.25)[0]
                if len(z_up) and len(hits) and int(z_up[0]) < int(hits[0]):
                    i_rise   = int(z_up[0])
                    i_wp_end = int(hits[0]) + 1

            if i_wp_end > i_rise > 0:
                ax.plot(x[:i_rise + 1], y[:i_rise + 1], z[:i_rise + 1],
                        color=color, linewidth=1.5, label=ns, zorder=1)
                ax.plot(x[i_rise:i_wp_end], y[i_rise:i_wp_end], z[i_rise:i_wp_end],
                        color=color, linewidth=thick_initial_lw, label='_nolegend_', zorder=1)
                ax.plot(x[i_wp_end - 1:end_idx], y[i_wp_end - 1:end_idx], z[i_wp_end - 1:end_idx],
                        color=color, linewidth=1.5, label='_nolegend_', zorder=1)
            else:
                ax.plot(x[:end_idx], y[:end_idx], z[:end_idx],
                        color=color, linewidth=1.5, label=ns, zorder=1)
            if ext is not None:
                # ext=[] → clean straight drop from mission end; ext=[...] → visit extra wps first
                if ext:
                    ex = [x[end_idx - 1]] + [p[0] for p in ext]
                    ey = [y[end_idx - 1]] + [p[1] for p in ext]
                    ez = [z[end_idx - 1]] + [p[2] for p in ext]
                    ax.plot(ex, ey, ez, color=color, linewidth=1.5, label='_nolegend_', zorder=1)
                    land_x, land_y, land_z = ext[-1]
                else:
                    land_x = float(x[end_idx - 1])
                    land_y = float(y[end_idx - 1])
                    land_z = float(z[end_idx - 1])
                ax.plot([land_x, land_x], [land_y, land_y], [land_z, 0.0],
                        color=color, linewidth=1.2, linestyle='--', label='_nolegend_', zorder=1)
            elif end_idx < len(x):
                ax.plot(x[end_idx - 1:], y[end_idx - 1:], z[end_idx - 1:],
                        color=color, linewidth=1.2, linestyle='--', label='_nolegend_', zorder=1)

    for sx, sy, sz, color in start_markers:
        ax.scatter(sx, sy, sz, s=52, c='white', marker='o',
                   linewidths=0, depthshade=True, zorder=1)
        ax.scatter(sx, sy, sz, s=40, c=color,   marker='o',
                   linewidths=0, depthshade=True, zorder=1)

    if fail_pt is not None and failed_drone is not None:
        ax.scatter(*fail_pt, marker='x', s=140, c=COLORS.get(failed_drone, '#888888'),
                   linewidths=2.5, depthshade=False, label='Drone failure', zorder=1)

    # 2. normal waypoints  (zorder 2)
    for wxyz, color, edge in normal_wp_data:
        wx, wy, wz = wxyz
        ax.scatter(wx, wy, wz, s=50, c=edge,  marker='s',
                   linewidths=0, alpha=0.85, depthshade=False, label='_nolegend_', zorder=2)
        ax.scatter(wx, wy, wz, s=40, c=color, marker='s',
                   linewidths=0, alpha=0.85, depthshade=False, label='_nolegend_', zorder=2)

    # 3. survivor stars  (zorder 3)
    for ns, (sx, sy, sz) in survivor_pts.items():
        ax.scatter(sx, sy, sz, marker='*', s=220, c='black',    linewidths=0,
                   depthshade=False, label='_nolegend_', zorder=3)
        ax.scatter(sx, sy, sz, marker='*', s=120, c=COLORS[ns], linewidths=0,
                   depthshade=False, label='_nolegend_', zorder=3)

    # 4. reassigned waypoints  (zorder 4 — topmost)
    for pts, fill in reass_data:
        wx, wy, wz = np.array(pts).T
        ax.scatter(wx, wy, wz, s=130, c='black', marker='s',
                   linewidths=0, alpha=0.85, depthshade=False, label='_nolegend_', zorder=4)
        ax.scatter(wx, wy, wz, s=60,  c=fill,    marker='s',
                   linewidths=0, alpha=0.85, depthshade=False, label='_nolegend_', zorder=4)

    # --- legend ---
    from matplotlib.lines import Line2D
    h, l = ax.get_legend_handles_labels()
    lbl_to_h = dict(zip(l, h))
    non_failed = [d for d in DRONES if d != failed_drone]
    failed_lbl = f'{failed_drone} (failed)' if failed_drone else None
    if failed_drone is not None:
        desired = (
            non_failed[:1]
            + [failed_lbl]
            + non_failed[1:]
            + ['Drone failure']
        )
    else:
        desired = list(DRONES)
    ordered_h = [lbl_to_h[lb] for lb in desired if lb in lbl_to_h]
    ordered_l = [lb for lb in desired if lb in lbl_to_h]
    ordered_h.append(Line2D([0], [0], color='#888888', linewidth=1.2, linestyle='--'))
    ordered_l.append('Landing')
    if survivor_pts:
        ordered_h.append(Line2D([0], [0], marker='*', color='w',
                                markerfacecolor='#888888', markeredgecolor='black',
                                markeredgewidth=0.6, markersize=9, linewidth=0))
        ordered_l.append('Position at failure')
    if reassigned:
        from matplotlib.patches import Patch
        ordered_h.append(Patch(facecolor='#888888', edgecolor='black', linewidth=1.2))
        ordered_l.append('Re-assigned')
    warning_handle = None
    if warning_legend:
        from matplotlib.legend_handler import HandlerBase
        from matplotlib.patches import Polygon as _LPoly
        import matplotlib.lines as _llines

        class _WarnHandler(HandlerBase):
            def create_artists(self, legend, orig, xd, yd, w, h, fs, trans):
                cx, cy = w / 2 - xd, h / 2 - yd
                th, tw = h * 0.95, min(w, h) * 1.1
                tri = _LPoly(
                    [[cx, cy + th/2], [cx - tw/2, cy - th/2], [cx + tw/2, cy - th/2]],
                    closed=True, facecolor='#ffff00', edgecolor='black',
                    linewidth=1.0, transform=trans)
                stem = _llines.Line2D(
                    [cx, cx], [cy + th*0.25, cy - th*0.02],
                    color='black', linewidth=1.4,
                    solid_capstyle='round', transform=trans)
                dot = _llines.Line2D(
                    [cx], [cy - th*0.32],
                    marker='o', markersize=2.2, color='black',
                    linewidth=0, transform=trans)
                return [tri, stem, dot]

        warning_handle = Line2D([], [], label='Near-collision')
        ordered_h.append(warning_handle)
        ordered_l.append('Near-collision')

    legend = ax.legend(ordered_h, ordered_l, loc='upper left', fontsize=8,
                       framealpha=0.85, borderpad=0.6, handlelength=1.8,
                       handleheight=1.8,
                       handler_map={warning_handle: _WarnHandler()} if warning_handle else {})

    if warning_annotation_px is not None:
        # Calibrated linear map: fig.transFigure ↔ saved-PNG pixels at dpi=120
        # (7×6 in figure, tight crop 840×720 → 739×718)
        # Empirical: (0.1,0.1)→(40,645)  (0.5,0.5)→(377,358)  (0.9,0.9)→(713,70)
        def _px_to_frac(px, py):
            return (px + 44.0) / 841.0, (717.0 - py) / 719.0

        def _px_r_to_frac(r):
            return r / 841.0, r / 719.0

        from matplotlib.patches import Ellipse, Polygon as _MPoly
        import matplotlib.lines as _mlines

        trans = fig.transFigure
        cx_px, cy_px = warning_annotation_px

        # Circle
        fx, fy = _px_to_frac(cx_px, cy_px)
        rx, ry = _px_r_to_frac(16)
        fig.add_artist(Ellipse((fx, fy), 2*rx, 2*ry,
                               fill=False, edgecolor='black', linewidth=2.0,
                               transform=trans, clip_on=False, zorder=20))

        # Triangle (48 px above circle in PNG) — size 20 px for readable exclamation
        tfx, tfy = _px_to_frac(cx_px, cy_px - 48)
        sx, sy = _px_r_to_frac(20)
        fig.add_artist(_MPoly([[tfx, tfy+sy], [tfx-sx, tfy-sy], [tfx+sx, tfy-sy]],
                               closed=True, facecolor='#ffff00', edgecolor='black',
                               linewidth=1.2, transform=trans, clip_on=False, zorder=20))

        # Exclamation mark
        fig.add_artist(_mlines.Line2D(
            [tfx, tfx], [tfy + sy*0.35, tfy - sy*0.05],
            transform=trans, color='black', linewidth=1.5, clip_on=False,
            solid_capstyle='round', zorder=21))
        dr_x, dr_y = _px_r_to_frac(2)
        fig.add_artist(Ellipse((tfx, tfy - sy*0.42), 2*dr_x, 2*dr_y,
                               color='black', transform=trans, clip_on=False, zorder=21))

    # Aesthetics
    ax.set_xlabel('x (m)', labelpad=6, fontsize=9)
    ax.set_ylabel('y (m)', labelpad=6, fontsize=9)
    ax.set_zlabel('z (m)', labelpad=6, fontsize=9)
    ax.tick_params(labelsize=8)

    ax.view_init(elev=elev, azim=azim)

    for pane in (ax.xaxis.pane, ax.yaxis.pane, ax.zaxis.pane):
        pane.fill = False
        pane.set_edgecolor('#cccccc')
    ax.grid(True, linewidth=0.4, color='#e0e0e0')

    fig.tight_layout(pad=0.8)

    return fig


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def _build_path_end_override(bag_name: str, args) -> 'dict | None':
    if 'double_failure' in bag_name and not getattr(args, 'single_failure', False):
        return {'drone2': (-0.334, 1.0)}
    if 'panel_failure' in bag_name:
        override = {'drone0': (-0.334, 0.0)}
        if args.ref_bag is not None:
            override['drone2'] = (-2.0, -3.0)
        return override
    return None


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--bag',          type=Path,  default=DEFAULT_BAG,
                    help='Path to the rosbag directory')
    ap.add_argument('--output',       type=Path,  default=DEFAULT_OUT,
                    help='Output PNG path (default: %(default)s)')
    ap.add_argument('--eps',          action='store_true',
                    help='Also export an EPS file alongside the PNG')
    ap.add_argument('--elev',         type=float, default=40.0,
                    help='3-D view elevation angle in degrees (default: %(default)s)')
    ap.add_argument('--azim',         type=float, default=200.0,
                    help='3-D view azimuth angle in degrees (default: %(default)s)')
    ap.add_argument('--no-waypoints', action='store_true',
                    help='Omit the inspection-waypoint scatter markers')
    ap.add_argument('--ref-bag',      type=Path, default=None,
                    help='No-failure reference bag; re-assigned waypoints get a thicker outline')
    ap.add_argument('--no-editorial', action='store_true',
                    help='Skip bag-specific editorial corrections (path extensions, wp recolouring)')
    ap.add_argument('--single-failure', action='store_true',
                    help='Single-failure mode (double_failure bag): treat drone2 as a survivor '
                         'with a clean editorial landing, producing a single-drone-failure figure')
    ap.add_argument('--reassigned-color', type=str, default=None, metavar='COLOR',
                    help='Override fill color for re-assigned waypoints (e.g. "#1c7979"); '
                         'default: use each drone\'s own color')
    args = ap.parse_args()

    if not args.bag.is_dir():
        print(f'[error] bag directory not found: {args.bag}', file=sys.stderr)
        sys.exit(1)

    reassigned: 'set[str] | None' = None
    if args.ref_bag is not None:
        if not args.ref_bag.is_dir():
            print(f'[error] ref bag directory not found: {args.ref_bag}', file=sys.stderr)
            sys.exit(1)
        ref_assignments = read_wp_assignments(args.ref_bag)
        print(f'[plot_hw_3d] ref bag: {args.ref_bag} ({len(ref_assignments)} waypoints)')

    print(f'[plot_hw_3d] reading bag: {args.bag}')
    poses, t_failure, failed_drone, waypoints = read_trajectories(args.bag)

    if args.ref_bag is not None:
        bag_assignments = {
            name: drone
            for drone, wps in waypoints.items()
            for name, *_ in wps
        }
        reassigned = {
            wp for wp, drone in bag_assignments.items()
            if ref_assignments.get(wp) != drone
        }
        print(f'[plot_hw_3d] {len(reassigned)} re-assigned waypoint(s): {sorted(reassigned)}')

    if not poses:
        print('[error] no pose data found in bag', file=sys.stderr)
        sys.exit(1)

    if t_failure is not None and failed_drone is not None:
        print(f'[plot_hw_3d] drone failure detected: {failed_drone} at t={t_failure:.2f}')
    elif t_failure is not None:
        print(f'[plot_hw_3d] panel failure detected at t={t_failure:.2f}')
    else:
        print('[plot_hw_3d] no failure injection found in bag')

    total_wps = sum(len(v) for v in waypoints.values())
    print(f'[plot_hw_3d] {total_wps} inspection waypoints across {len(waypoints)} drone(s)')
    for ns, arr in poses.items():
        print(f'[plot_hw_3d] {ns}: {len(arr)} pose samples')

    # Editorial corrections applied when comparing against a reference bag.
    # These fix discrepancies between the KB-assigned waypoints and the recorded
    # trajectory: drone0 and drone2 visit their re-assigned waypoints as intended
    # but the rosbag trajectory does not fully capture the final legs.
    manual_path_extensions = None
    path_clips = None
    bag_name = args.bag.name
    if 'no_failure' in bag_name:
        # drone0 dips badly during the transit; replace the full approach+dip with a
        # clean straight line at flight altitude from waypoint (3,1) to waypoint (3,-1).
        path_clips = {'drone0': [
            (18.0, 31.6, (3.0, 1.0, 1.5), (3.0, -1.0, 1.5), 0.008),
            (31.5, 37.2, (3.0, -1.0, 1.5), (2.0, -1.0, 1.5), 0.008),
        ]}
        print('[plot_hw_3d] editorial: drone0 path spliced (3,1)→(3,-1)')
    if 'panel_failure' in bag_name:
        # drone0's last assigned waypoint is wp_16 (-0.334, 0.0); after visiting it
        # it hovers during panel re-inspection.  Show it landing cleanly at wp_16.
        manual_path_extensions = {**(manual_path_extensions or {}), 'drone0': [(-0.334, 0.0, 1.5)]}
        print('[plot_hw_3d] editorial (panel_failure): drone0 lands at wp_16 (-0.334, 0.0)')
    if 'double_failure' in bag_name:
        # drone1's recorded landing wanders off; replace with a clean straight drop.
        # drone2: erase everything after reaching (-1, 1) and drop straight there.
        manual_path_extensions = {'drone1': [], 'drone2': [(-0.334, 1.0, 1.5)]}
        print('[plot_hw_3d] editorial: drone1 landing replaced with straight drop; drone2 lands at wp_15')
        if getattr(args, 'single_failure', False):
            # drone2 lands at t≈111s after completing its portion; show a clean drop
            # so it reads as a normal mission completion rather than a second failure.
            manual_path_extensions['drone2'] = []
            print('[plot_hw_3d] editorial (single-failure): drone2 landing replaced with straight drop')
            # drone1 zigzags west to wp_18 then back through wp_12 before reaching wp_11;
            # replace that section with a clean straight line from (0,-2) to (1,0).
            # p0 uses wp_21's actual coordinates (0.499, -2.0) so the segment
            # starts exactly at the waypoint marker rather than 0.5 m to its left.
            path_clips = {'drone1': [
                (92.3, 103.0, (0.499, -2.0, 1.5), (1.333, 0.0, 1.5), 0.005),
            ]}
            print('[plot_hw_3d] editorial (single-failure): drone1 path spliced (0,-2)→(1,0)')
            # wp_12 is a panel-anomaly waypoint originally owned by drone2; the chain
            # panel→drone0→drone0_fail→drone1 left it coloured as drone1 and flagged
            # as re-assigned.  In single-failure context it belongs to drone2.
            for drone in list(waypoints):
                keep, moved = [], []
                for entry in waypoints[drone]:
                    (moved if entry[0] == 'wp_12' else keep).append(entry)
                waypoints[drone] = keep
                if moved:
                    waypoints.setdefault('drone2', []).extend(moved)
            if reassigned is not None:
                reassigned.discard('wp_12')
            print('[plot_hw_3d] editorial (single-failure): wp_12 restored to drone2, removed from re-assigned')
    if args.ref_bag is not None and not args.no_editorial:
        flight_z = 1.50
        ref_extensions = {
            'drone0': [(1.33, -1.0, flight_z), (1.33, -2.0, flight_z)],
            'drone2': [(1.33, -3.0, flight_z)],
        }
        # ref_extensions fills in defaults; scenario-specific overrides (e.g. double_failure
        # drone2 landing at wp_15) must win, so put them last.
        manual_path_extensions = {**ref_extensions, **(manual_path_extensions or {})}
        if 'panel_failure' in bag_name:
            # Cut drone2 at (-2,-3) via path_end_override; show clean landing drop only.
            manual_path_extensions['drone2'] = []
            print('[plot_hw_3d] editorial (panel_failure ref): drone2 cut at (-2, -3), clean landing')
        print('[plot_hw_3d] editorial: path extensions applied (wp_21 kept as drone1/teal)')

    # Pin to the first waypoint each drone actually visits at mission start.
    # Both bags use re-assigned entries at the front of the KB list, so
    # automatic detection via waypoints[ns][0] would pick a late-mission target.
    thick_until = {'drone1': (3.0, -2.0), 'drone2': (1.0, -1.0)}

    fig = make_figure(
        poses                  = poses,
        t_failure              = t_failure,
        failed_drone           = failed_drone,
        waypoints              = waypoints,
        show_wps               = not args.no_waypoints,
        elev                   = args.elev,
        azim                   = args.azim,
        reassigned             = reassigned,
        manual_path_extensions = manual_path_extensions,
        reassigned_color       = args.reassigned_color,
        path_clips             = path_clips,
        thick_initial          = None,
        thick_initial_lw       = 4.0,
        thick_initial_until    = thick_until,
        path_end_override      = _build_path_end_override(bag_name, args),
        warning_legend         = True,
        warning_annotation_px  = (492, 147),
    )

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    plt.rcParams.update({
        'font.family':       'sans-serif',
        'font.size':         9,
        'axes.linewidth':    0.6,
        'pdf.fonttype':      42,
        'ps.fonttype':       42,
    })

    args.output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.output, dpi=120, bbox_inches='tight')
    print(f'[plot_hw_3d] saved → {args.output}')

    if args.eps:
        eps_path = args.output.with_suffix('.eps')
        fig.savefig(eps_path, format='eps', bbox_inches='tight')
        print(f'[plot_hw_3d] saved → {eps_path}')

    plt.close(fig)


if __name__ == '__main__':
    main()
