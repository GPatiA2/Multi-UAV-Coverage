#!/usr/bin/env python3
"""Interactive tuner for rotated_panels_pub.py parameters.

Controls
--------
Left-drag on cyan block  : move block (--offset-x / --offset-y)
Middle-drag              : pan canvas
Scroll wheel             : zoom
Trackbar 'angle x10'    : rotation 0-360 deg (0.1 deg steps)
Trackbar 'offset_x x100': X offset -10..10 m
Trackbar 'offset_y x100': Y offset -10..10 m
s                        : save parameters into rotated_panels_pub.py
q                        : quit
"""

import math
import pathlib
import re
import sys

import cv2
import numpy as np

# ── panel geometry ─────────────────────────────────────────────────────────────
PW, PH = 0.38, 0.14  # metres

PANELS = [
    (-1,3.0),(0,3.0),(1,3.0),(2,3.0),(3,3.0),
    (3,2.1665),(2,2.1665),(1,2.1665),(0,2.1665),(-1,2.1665),
    (-1,1.333),(0,1.333),(1,1.333),(2,1.333),(3,1.333),
    (-1,-0.334),(0,-0.334),(1,-0.334),(2,-0.334),(3,-0.334),
    (3,0.4995),(2,0.4995),(1,0.4995),(0,0.4995),(-1,0.4995),
    (-1,-2.0),(0,-2.0),(1,-2.0),(2,-2.0),(3,-2.0),
    (3,-1.1665),(2,-1.1665),(1,-1.1665),(0,-1.1665),(-1,-1.1665),
    (-1,2.58325),(-1,1.74975),(-1,0.91625),(-1,0.08275),(-1,-0.75025),(-1,-1.58325),
    (0,2.58325),(0,1.74975),(0,0.91625),(0,0.08275),(0,-0.75025),(0,-1.58325),
    (1,2.58325),(1,1.74975),(1,0.91625),(1,0.08275),(1,-0.75025),(1,-1.58325),
    (2,2.58325),(2,1.74975),(2,0.91625),(2,0.08275),(2,-0.75025),(2,-1.58325),
    (3,2.58325),(3,1.74975),(3,0.91625),(3,0.08275),(3,-0.75025),(3,-1.58325),
]

# Waypoint spheres from the rosbag /waypoints topic (ns='waypoints', z=1.5 ignored)
WAYPOINTS = [
    (-1.0,3.0),(0.0,3.0),(1.0,3.0),(2.0,3.0),(3.0,3.0),
    (3.0,2.1665),(2.0,2.1665),(1.0,2.1665),(0.0,2.1665),(-1.0,2.1665),
    (-1.0,1.333),(0.0,1.333),(1.0,1.333),(2.0,1.333),(3.0,1.333),
    (-1.0,-0.334),(0.0,-0.334),(1.0,-0.334),(2.0,-0.334),(3.0,-0.334),
    (3.0,0.4995),(2.0,0.4995),(1.0,0.4995),(0.0,0.4995),(-1.0,0.4995),
    (-1.0,-2.0),(0.0,-2.0),(1.0,-2.0),(2.0,-2.0),(3.0,-2.0),
    (3.0,-1.1665),(2.0,-1.1665),(1.0,-1.1665),(0.0,-1.1665),(-1.0,-1.1665),
]

# Extra columns added to the right of the block
EXTRA_COLS = 2
_RIGHT_X   = max(px for px, _ in PANELS)
_xs_sorted = sorted(set(px for px, _ in PANELS), reverse=True)
_COL_DX    = round(_xs_sorted[0] - _xs_sorted[1], 5)
_RIGHT_YS  = sorted(set(py for px, py in PANELS if abs(px - _RIGHT_X) < 0.001))
EXTRA_PANELS = [
    (_RIGHT_X + k * _COL_DX, py)
    for k in range(1, EXTRA_COLS + 1)
    for py in _RIGHT_YS
]

# The cyan (rotated) block includes the extra cols; grey block is original only
ROT_PANELS = PANELS + EXTRA_PANELS

# Original spacings (used as reference for col_sep / row_sep scaling)
ORIG_COL_SEP = _COL_DX                                           # 1.0 m
ORIG_ROW_SEP = round(
    sorted(set(py for _, py in PANELS), reverse=True)[0] -
    sorted(set(py for _, py in PANELS), reverse=True)[1], 5)     # ~0.41675 m

WIN = 'Panel Tuner  |  drag=move  scroll=zoom  mid=pan  s=save  q=quit'

# ── mutable state ──────────────────────────────────────────────────────────────
S = {'angle': 90.0, 'ox': 0.0, 'oy': 0.0,
     'col_sep': ORIG_COL_SEP, 'row_sep': ORIG_ROW_SEP}

_W, _H  = 960, 720
_scale  = 75.0    # px per metre
_vox    = 0.0     # canvas px of world origin (set in main)
_voy    = 0.0

_drag = {'on': False, 'x0': 0, 'y0': 0, 'ox0': 0.0, 'oy0': 0.0}
_pan  = {'on': False, 'x0': 0, 'y0': 0, 'vox0': 0.0, 'voy0': 0.0}


# ── geometry ───────────────────────────────────────────────────────────────────
def w2c(wx, wy):
    return int(_vox + wx * _scale), int(_voy - wy * _scale)

def c2w(cx, cy):
    return (cx - _vox) / _scale, (_voy - cy) / _scale

def rotated_pos(px, py):
    # Scale spacing, then rotate+translate
    sx = px * (S['col_sep'] / ORIG_COL_SEP)
    sy = py * (S['row_sep'] / ORIG_ROW_SEP)
    a = math.radians(S['angle'])
    ca, sa = math.cos(a), math.sin(a)
    return ca * sx - sa * sy + S['ox'], sa * sx + ca * sy + S['oy']

def hit_rotated(mx, my):
    r = max(PW, PH) * _scale * 0.9
    for px, py in ROT_PANELS:
        rpx, rpy = rotated_pos(px, py)
        cx, cy = w2c(rpx, rpy)
        if math.hypot(mx - cx, my - cy) < r:
            return True
    return False


# ── drawing ────────────────────────────────────────────────────────────────────
def _draw_panel(img, wx, wy, yaw_rad, fill, edge):
    hw, hh = PW / 2, PH / 2
    cy_a, sy_a = math.cos(yaw_rad), math.sin(yaw_rad)
    corners = [(-hw,-hh),(hw,-hh),(hw,hh),(-hw,hh)]
    pts = []
    for lx, ly in corners:
        rx = cy_a * lx - sy_a * ly
        ry = sy_a * lx + cy_a * ly
        sx, sy = w2c(wx + rx, wy + ry)
        pts.append([sx, sy])
    pts = np.array(pts, np.int32)
    cv2.fillPoly(img, [pts], fill)
    cv2.polylines(img, [pts], True, edge, 1)


def _draw_grid(img):
    xlo = int(c2w(0, 0)[0]) - 1
    xhi = int(c2w(_W, 0)[0]) + 2
    ylo = int(c2w(0, _H)[1]) - 1
    yhi = int(c2w(0, 0)[1]) + 2
    gc = (40, 45, 55)
    ac = (80, 90, 105)
    for x in range(xlo, xhi):
        cx, _ = w2c(x, 0)
        cv2.line(img, (cx, 0), (cx, _H), ac if x == 0 else gc, 1)
        if x != 0:
            cv2.putText(img, str(x), (cx + 2, _H - 6),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.35, (90, 105, 125), 1)
    for y in range(ylo, yhi):
        _, cy = w2c(0, y)
        cv2.line(img, (0, cy), (_W, cy), ac if y == 0 else gc, 1)
        if y != 0:
            cv2.putText(img, str(y), (4, cy - 3),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.35, (90, 105, 125), 1)


def render():
    img = np.zeros((_H, _W, 3), np.uint8)
    img[:] = (18, 22, 30)

    _draw_grid(img)

    # Original panels — slate blue
    for px, py in PANELS:
        _draw_panel(img, px, py, 0.0, (55, 72, 100), (90, 115, 155))

    # Rotated panels (+ extra cols) — cyan
    a_rad = math.radians(S['angle'])
    for px, py in ROT_PANELS:
        rpx, rpy = rotated_pos(px, py)
        _draw_panel(img, rpx, rpy, a_rad, (25, 160, 140), (0, 220, 195))

    # Waypoint spheres from /waypoints topic — orange filled circles
    r_px = max(4, int(0.12 * _scale))
    for wx, wy in WAYPOINTS:
        cx, cy = w2c(wx, wy)
        cv2.circle(img, (cx, cy), r_px, (30, 120, 220), -1)
        cv2.circle(img, (cx, cy), r_px, (60, 170, 255), 1)

    info = (f"angle={S['angle']:.1f} deg    "
            f"offset-x={S['ox']:.3f} m    "
            f"offset-y={S['oy']:.3f} m    "
            f"col_sep={S['col_sep']:.3f} m    "
            f"row_sep={S['row_sep']:.4f} m    "
            f"zoom={_scale:.0f} px/m")
    cv2.putText(img, info, (8, 18),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 220, 195), 1, cv2.LINE_AA)
    cv2.putText(img, 's = save to rotated_panels_pub.py    q = quit',
                (8, _H - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (90, 105, 125), 1)

    cv2.imshow(WIN, img)


# ── save ───────────────────────────────────────────────────────────────────────
def save_params():
    path = pathlib.Path(__file__).parent / 'rotated_panels_pub.py'
    lines = path.read_text().splitlines(keepends=True)
    out = []
    for line in lines:
        if "'--angle'" in line and 'default=' in line:
            line = re.sub(r'default=[-0-9.]+', f'default={S["angle"]:.1f}', line)
        elif "'--offset-x'" in line and 'default=' in line:
            line = re.sub(r'default=[-0-9.]+', f'default={S["ox"]:.3f}', line)
        elif "'--offset-y'" in line and 'default=' in line:
            line = re.sub(r'default=[-0-9.]+', f'default={S["oy"]:.3f}', line)
        elif "'--col-sep'" in line and 'default=' in line:
            line = re.sub(r'default=[-0-9.]+', f'default={S["col_sep"]:.4f}', line)
        elif "'--row-sep'" in line and 'default=' in line:
            line = re.sub(r'default=[-0-9.]+', f'default={S["row_sep"]:.5f}', line)
        out.append(line)
    path.write_text(''.join(out))
    print(f'\n-- saved to rotated_panels_pub.py --')
    print(f'  --angle    {S["angle"]:.1f}')
    print(f'  --offset-x {S["ox"]:.3f}')
    print(f'  --offset-y {S["oy"]:.3f}')
    print(f'  --col-sep  {S["col_sep"]:.4f}')
    print(f'  --row-sep  {S["row_sep"]:.5f}')
    print('------------------------------------\n')


# ── trackbar callbacks ─────────────────────────────────────────────────────────
def _tb_angle(v):
    S['angle'] = v * 0.1
    render()

def _tb_ox(v):
    S['ox'] = (v - 1000) * 0.01
    render()

def _tb_oy(v):
    S['oy'] = (v - 1000) * 0.01
    render()

def _tb_col_sep(v):
    S['col_sep'] = max(v, 1) * 0.01
    render()

def _tb_row_sep(v):
    S['row_sep'] = max(v, 1) * 0.001
    render()

def _sync_trackbars():
    cv2.setTrackbarPos('angle x10',      WIN, max(0,    min(3600, int(S['angle'] * 10))))
    cv2.setTrackbarPos('offset_x x100',  WIN, max(0,    min(2000, int(S['ox'] * 100) + 1000)))
    cv2.setTrackbarPos('offset_y x100',  WIN, max(0,    min(2000, int(S['oy'] * 100) + 1000)))
    cv2.setTrackbarPos('col_sep x100',   WIN, max(1,    min(500,  int(S['col_sep'] * 100))))
    cv2.setTrackbarPos('row_sep x1000',  WIN, max(1,    min(2000, int(S['row_sep'] * 1000))))


# ── mouse ──────────────────────────────────────────────────────────────────────
def _mouse(event, x, y, flags, param):
    global _scale, _vox, _voy

    if event == cv2.EVENT_LBUTTONDOWN:
        if hit_rotated(x, y):
            _drag.update(on=True, x0=x, y0=y, ox0=S['ox'], oy0=S['oy'])

    elif event == cv2.EVENT_LBUTTONUP:
        _drag['on'] = False

    elif event == cv2.EVENT_MBUTTONDOWN:
        _pan.update(on=True, x0=x, y0=y, vox0=_vox, voy0=_voy)

    elif event == cv2.EVENT_MBUTTONUP:
        _pan['on'] = False

    elif event == cv2.EVENT_MOUSEMOVE:
        if _drag['on']:
            S['ox'] = _drag['ox0'] + (x - _drag['x0']) / _scale
            S['oy'] = _drag['oy0'] - (y - _drag['y0']) / _scale  # Y flip
            _sync_trackbars()
            render()
        elif _pan['on']:
            _vox = _pan['vox0'] + (x - _pan['x0'])
            _voy = _pan['voy0'] + (y - _pan['y0'])
            render()

    elif event == cv2.EVENT_MOUSEWHEEL:
        wx, wy = c2w(x, y)
        factor = 1.1 if flags > 0 else 0.91
        _scale = max(10.0, min(300.0, _scale * factor))
        _vox = x - wx * _scale
        _voy = y + wy * _scale
        render()


# ── main ───────────────────────────────────────────────────────────────────────
def main():
    global _vox, _voy

    _vox = _W / 2 - 1.0 * _scale
    _voy = _H / 2 + 0.5 * _scale

    cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WIN, _W, _H + 175)
    cv2.setMouseCallback(WIN, _mouse)

    cv2.createTrackbar('angle x10',     WIN, int(S['angle'] * 10),           3600, _tb_angle)
    cv2.createTrackbar('offset_x x100', WIN, 1000,                           2000, _tb_ox)
    cv2.createTrackbar('offset_y x100', WIN, 1000,                           2000, _tb_oy)
    cv2.createTrackbar('col_sep x100',  WIN, int(S['col_sep'] * 100),         500, _tb_col_sep)
    cv2.createTrackbar('row_sep x1000', WIN, int(S['row_sep'] * 1000),       2000, _tb_row_sep)

    render()

    while True:
        key = cv2.waitKey(50) & 0xFF
        if key == ord('q'):
            break
        elif key == ord('s'):
            save_params()

    cv2.destroyAllWindows()
    return 0


if __name__ == '__main__':
    sys.exit(main())
