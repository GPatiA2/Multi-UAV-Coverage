#!/usr/bin/env python3

# Copyright 2024 Universidad Politécnica de Madrid
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the Universidad Politécnica de Madrid nor the names
#      of its contributors may be used to endorse or promote products derived
#      from this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

"""Interactive waypoint assignment editor.

Displays all waypoints from a manual_assignments YAML file on a 2-D plot.
Select a drone in the left panel, then click waypoints to reassign them.

Controls:
  Click waypoint   — assign to the active drone
  S                — save to file
  Close window     — auto-saves if there are unsaved changes

Usage:
    python3 assign_waypoints.py manual_assignments/my_file.yaml
"""

__authors__ = 'Guillermo GP-Lenza'
__copyright__ = 'Copyright (c) 2024 Universidad Politécnica de Madrid'
__license__ = 'BSD-3-Clause'

import argparse
import sys
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
from matplotlib.widgets import RadioButtons, Button
import yaml

DRONE_COLORS = ['#4C72B0', '#DD8452', '#55A868', '#C44E52', '#8172B3', '#937860']

# Left panel geometry constants (figure coordinates)
PANEL_X      = 0.01   # left edge of all panel widgets
PANEL_W      = 0.14   # width of all panel widgets
BTN_H        = 0.055  # height of each button
ROW_H        = 0.045  # height per drone row (radio + count)
HDR_H        = 0.03   # height of section headers
GAP          = 0.015  # vertical gap between sections
BOTTOM       = 0.06   # figure bottom margin


# ── file I/O ──────────────────────────────────────────────────────────────────

def _fmt_coord(v: float) -> str:
    s = f'{v:.6f}'.rstrip('0').rstrip('.')
    return '0' if s in ('', '-0') else s


def load_yaml(path: str) -> tuple[dict, dict, dict]:
    with open(path, encoding='utf-8') as f:
        payload = yaml.safe_load(f)
    catalogue = {
        str(k): (float(v['x']), float(v['y']))
        for k, v in payload['waypoints'].items()
    }
    assignment: dict[str, str] = {}
    for drone, wps in payload['assignments'].items():
        for wp in (wps or []):
            assignment[str(wp)] = str(drone)
    return payload, catalogue, assignment


def save_yaml(path: str, payload: dict, catalogue: dict,
              assignment: dict, all_drones: list) -> None:
    drone_lists: dict[str, list] = {d: [] for d in all_drones}
    for wp_name in sorted(catalogue, key=lambda n: int(n.split('_')[1])):
        drone = assignment.get(wp_name)
        if drone in drone_lists:
            drone_lists[drone].append(wp_name)

    with open(path, 'w', encoding='utf-8') as f:
        f.write(
            f'# Assignment file: {Path(path).name}\n'
            '# Edit assignments: move waypoint names between drone lists to reassign.\n'
            '# Waypoint coordinates are defined once under "waypoints:" — never duplicate them.\n\n'
        )
        f.write(f'takeoff_height: {payload.get("takeoff_height", 2.0)}\n')
        f.write(f'takeoff_timeout: {payload.get("takeoff_timeout", 30.0)}\n')
        f.write(f'mission_id: {payload.get("mission_id", 0)}\n\n')
        f.write('waypoints:\n')
        for wp_name in sorted(catalogue, key=lambda n: int(n.split('_')[1])):
            x, y = catalogue[wp_name]
            f.write(f'  {wp_name}: {{x: {_fmt_coord(x)}, y: {_fmt_coord(y)}}}\n')
        f.write('\nassignments:\n')
        for drone in all_drones:
            wps = drone_lists[drone]
            if not wps:
                f.write(f'  {drone}: []\n')
            else:
                f.write(f'  {drone}:\n')
                for wp in wps:
                    f.write(f'    - {wp}\n')


# ── main ──────────────────────────────────────────────────────────────────────

def main() -> int:
    parser = argparse.ArgumentParser(description='Interactive waypoint assignment editor')
    parser.add_argument('assignments', help='Path to the YAML assignment file')
    args = parser.parse_args()

    path = args.assignments
    payload, catalogue, assignment = load_yaml(path)

    all_drones: list[str] = list(payload['assignments'].keys())
    drone_color: dict[str, str] = {
        d: DRONE_COLORS[i % len(DRONE_COLORS)] for i, d in enumerate(all_drones)
    }

    wp_names = sorted(catalogue, key=lambda n: int(n.split('_')[1]))
    xs = np.array([catalogue[n][0] for n in wp_names])
    ys = np.array([catalogue[n][1] for n in wp_names])

    def face_colors() -> list:
        return [drone_color.get(assignment.get(n, all_drones[0]), '#aaaaaa')
                for n in wp_names]

    # ── main plot ─────────────────────────────────────────────────────────────
    fig, ax = plt.subplots(figsize=(13, 8))
    plt.subplots_adjust(left=0.18, bottom=BOTTOM, right=0.97, top=0.93)

    scatter = ax.scatter(
        xs, ys, c=face_colors(), s=90,
        edgecolors='white', linewidths=0.5,
        picker=True, pickradius=12, zorder=3,
    )
    ax.set_aspect('equal')
    ax.grid(True, alpha=0.25, linestyle='--')
    ax.set_title(Path(path).name, fontsize=11)
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')

    for i, name in enumerate(wp_names):
        ax.annotate(name, (xs[i], ys[i]),
                    textcoords='offset points', xytext=(5, 3),
                    fontsize=6, color='#444444', alpha=0.7)

    legend = ax.legend(
        handles=[Patch(facecolor=drone_color[d], label=d) for d in all_drones],
        loc='upper right', fontsize=9,
    )

    status_text = ax.text(
        0.5, 0.01, '', transform=ax.transAxes,
        ha='center', fontsize=9, color='#2a6b2a',
        bbox=dict(boxstyle='round,pad=0.2', facecolor='#eaffea', alpha=0.0),
    )

    state: dict = {'active_drone': all_drones[0], 'dirty': False}

    # ── dynamic left panel ────────────────────────────────────────────────────
    # Axes are rebuilt every time a drone is added.
    # Layout (figure coords), stacked bottom-up:
    #   BOTTOM + GAP               : Save button
    #   + BTN_H + GAP              : Add Drone button
    #   + BTN_H + GAP              : Counts section  (HDR_H + ROW_H * n)
    #   + counts_h + GAP           : Radio section   (HDR_H + ROW_H * n)

    panel_axes: dict = {}   # holds current widget axes so we can remove them

    def panel_rebuild() -> None:
        """Remove old panel axes and create fresh ones for the current drone list."""
        for key, obj in panel_axes.items():
            if key.endswith('_ax'):
                obj.remove()
        panel_axes.clear()

        n = len(all_drones)
        counts_h = HDR_H + ROW_H * n
        radio_h  = HDR_H + ROW_H * n

        y_save   = BOTTOM + GAP
        y_add    = y_save  + BTN_H + GAP
        y_counts = y_add   + BTN_H + GAP
        y_radio  = y_counts + counts_h + GAP

        # Save button
        ax_save = fig.add_axes([PANEL_X, y_save, PANEL_W, BTN_H])
        btn = Button(ax_save, 'Save  [S]', color='#d4edda', hovercolor='#a8d5b5')
        btn.on_clicked(lambda _: do_save())
        panel_axes['save_ax'] = ax_save
        panel_axes['save_btn'] = btn   # keep reference so it isn't GC'd

        # Add Drone button
        ax_add = fig.add_axes([PANEL_X, y_add, PANEL_W, BTN_H])
        btn_add = Button(ax_add, '+ Add drone', color='#dde8f8', hovercolor='#b3ccee')
        btn_add.on_clicked(lambda _: add_drone())
        panel_axes['add_ax'] = ax_add
        panel_axes['add_btn'] = btn_add

        # Counts display
        ax_counts = fig.add_axes([PANEL_X, y_counts, PANEL_W, counts_h])
        ax_counts.axis('off')
        ax_counts.set_title('Waypoints', fontsize=8, pad=2)
        counts = {d: sum(1 for v in assignment.values() if v == d) for d in all_drones}
        lines = '\n'.join(
            f'{d}:  {counts[d]}' for d in all_drones
        )
        panel_axes['counts_ax'] = ax_counts
        panel_axes['counts_txt'] = ax_counts.text(
            0.08, 0.95, lines,
            transform=ax_counts.transAxes,
            va='top', fontsize=9, fontfamily='monospace',
        )

        # Radio buttons
        ax_radio = fig.add_axes([PANEL_X, y_radio, PANEL_W, radio_h])
        ax_radio.set_title('Active drone', fontsize=8, pad=2)
        radio = RadioButtons(ax_radio, all_drones, activecolor='#333333')
        # Restore previously active drone if it still exists
        if state['active_drone'] in all_drones:
            radio.set_active(all_drones.index(state['active_drone']))
        for lbl, drone in zip(radio.labels, all_drones):
            lbl.set_color(drone_color[drone])
            lbl.set_fontsize(9)
        radio.on_clicked(lambda label: state.update(active_drone=label))
        panel_axes['radio_ax'] = ax_radio
        panel_axes['radio'] = radio

        fig.canvas.draw_idle()

    def refresh_counts() -> None:
        counts_txt = panel_axes.get('counts_txt')
        if counts_txt is None:
            return
        counts = {d: sum(1 for v in assignment.values() if v == d) for d in all_drones}
        lines = '\n'.join(f'{d}:  {counts[d]}' for d in all_drones)
        counts_txt.set_text(lines)

    def refresh_legend() -> None:
        legend.remove()
        ax.legend(
            handles=[Patch(facecolor=drone_color[d], label=d) for d in all_drones],
            loc='upper right', fontsize=9,
        )

    # ── actions ───────────────────────────────────────────────────────────────

    def set_status(msg: str, color: str = '#2a6b2a') -> None:
        status_text.set_text(msg)
        status_text.set_color(color)
        status_text.get_bbox_patch().set_alpha(0.8 if msg else 0.0)
        fig.canvas.draw_idle()

    def do_save() -> None:
        save_yaml(path, payload, catalogue, assignment, all_drones)
        state['dirty'] = False
        set_status(f'Saved → {Path(path).name}')

    def add_drone() -> None:
        # Generate next droneN name not already in use
        existing = set(all_drones)
        i = 0
        while f'drone{i}' in existing:
            i += 1
        name = f'drone{i}'
        drone_color[name] = DRONE_COLORS[len(all_drones) % len(DRONE_COLORS)]
        all_drones.append(name)
        state['active_drone'] = name
        panel_rebuild()
        refresh_legend()
        set_status(f'Added {name}', '#1a4a8a')

    # ── pick handler ──────────────────────────────────────────────────────────

    def on_pick(event) -> None:
        if event.artist is not scatter:
            return
        dists = (xs[event.ind] - event.mouseevent.xdata) ** 2 + \
                (ys[event.ind] - event.mouseevent.ydata) ** 2
        idx = event.ind[int(np.argmin(dists))]

        wp = wp_names[idx]
        prev = assignment.get(wp, '—')
        new_drone = state['active_drone']
        if prev == new_drone:
            return

        assignment[wp] = new_drone
        scatter.set_facecolors(face_colors())
        refresh_counts()
        state['dirty'] = True
        set_status(f'{wp}:  {prev} → {new_drone}', '#1a4a8a')

    fig.canvas.mpl_connect('pick_event', on_pick)

    def on_key(event) -> None:
        if event.key == 's':
            do_save()

    fig.canvas.mpl_connect('key_press_event', on_key)

    def on_close(_) -> None:
        if state['dirty']:
            save_yaml(path, payload, catalogue, assignment, all_drones)
            print(f'[assign_waypoints] unsaved changes — auto-saved to {path}')

    fig.canvas.mpl_connect('close_event', on_close)

    # ── initial render ────────────────────────────────────────────────────────
    panel_rebuild()
    plt.show()
    return 0


if __name__ == '__main__':
    sys.exit(main())
