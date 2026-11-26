"""Interactive linewidth tuner for the thick initial path segments.

Controls
--------
  Slider  — adjust linewidth (1–30)
  Space   — regenerate figure with current slider value
  Q / Esc — quit and print chosen value
"""
import sys
import io
from pathlib import Path

import cv2
import numpy as np

# ── locate the metric_scripts package ────────────────────────────────────────
ROOT = Path(__file__).parent
sys.path.insert(0, str(ROOT / 'metric_scripts'))

from plot_hw_trajectory_3d import (
    read_trajectories,
    read_wp_assignments,
    make_figure,
)

# ── load data once ────────────────────────────────────────────────────────────
BAG     = ROOT / 'rosbag/rosbags/rosbag2_real_paths_2_OK_double_failure'
REF_BAG = ROOT / 'rosbag/rosbags/rosbag2_real_paths_2_OK_no_failure'

print('[tuner] reading bag …')
poses, t_failure, failed_drone, waypoints = read_trajectories(BAG)

ref_assignments = read_wp_assignments(REF_BAG)
bag_assignments = {
    name: drone
    for drone, wps in waypoints.items()
    for name, *_ in wps
}
reassigned = {wp for wp, drone in bag_assignments.items()
              if ref_assignments.get(wp) != drone}

# Single-failure editorial
#  drone1 clean landing
manual_path_extensions = {'drone1': [], 'drone2': []}

#  drone1 path clip: wp_21 → wp_11
# We apply clips inline when rendering, via make_figure's path_clips arg
path_clips = {'drone1': [
    (92.3, 103.0, (0.499, -2.0, 1.5), (1.333, 0.0, 1.5), 0.005),
]}

# Restore wp_12 to drone2
for drone in list(waypoints):
    keep, moved = [], []
    for entry in waypoints[drone]:
        (moved if entry[0] == 'wp_12' else keep).append(entry)
    waypoints[drone] = keep
    if moved:
        waypoints.setdefault('drone2', []).extend(moved)
reassigned.discard('wp_12')

print('[tuner] data ready — press Space to render, Q/Esc to quit')

# ── rendering helper ──────────────────────────────────────────────────────────
def render(lw: float) -> np.ndarray:
    """Return a BGR image of the figure at the given thick linewidth."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    fig = make_figure(
        poses=poses,
        t_failure=t_failure,
        failed_drone=failed_drone,
        waypoints={k: list(v) for k, v in waypoints.items()},  # shallow copy
        show_wps=True,
        elev=40.0,
        azim=200.0,
        reassigned=set(reassigned),
        manual_path_extensions=manual_path_extensions,
        path_clips=path_clips,
        thick_initial={'drone1', 'drone2'},
        thick_initial_lw=lw,
    )

    buf = io.BytesIO()
    fig.savefig(buf, format='png', dpi=120, bbox_inches='tight')
    plt.close(fig)
    buf.seek(0)
    arr = np.frombuffer(buf.read(), dtype=np.uint8)
    img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
    return img


# ── cv2 window ────────────────────────────────────────────────────────────────
WIN = 'Linewidth Tuner  (Space=render  Q/Esc=quit)'
cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
cv2.resizeWindow(WIN, 1000, 780)

INIT_LW = 9
cv2.createTrackbar('Linewidth', WIN, INIT_LW, 30, lambda v: None)

# Show placeholder until first render
placeholder = np.full((780, 1000, 3), 40, dtype=np.uint8)
msg = 'Press Space to render'
cv2.putText(placeholder, msg, (300, 390),
            cv2.FONT_HERSHEY_SIMPLEX, 1.2, (200, 200, 200), 2)
cv2.imshow(WIN, placeholder)

current_lw = INIT_LW

while True:
    key = cv2.waitKey(50) & 0xFF

    if key in (ord('q'), ord('Q'), 27):   # Q or Esc
        break

    if key == ord(' '):
        current_lw = max(1, cv2.getTrackbarPos('Linewidth', WIN))
        print(f'[tuner] rendering lw={current_lw} …')
        img = render(float(current_lw))
        cv2.imshow(WIN, img)
        cv2.setWindowTitle(WIN, f'lw={current_lw}  —  Space=render  Q/Esc=quit')
        print(f'[tuner] done  (current linewidth = {current_lw})')

cv2.destroyAllWindows()
print(f'\n>>> Chosen linewidth: {current_lw}')
