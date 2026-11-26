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

"""Manual assignment sender — bypasses the auction by writing KB facts directly.

Simulates a completed auction so that the KB monitor's on_auction_completed
handler fires and builds go-to missions from pre-designed waypoint assignments.

Steps:
  1. Reads per-drone waypoint assignments from a YAML file.
  2. Writes assignedTo / xCoord / yCoord facts to each drone's KB.
  3. Sends a takeoff-only EXECUTE mission to every drone.
  4. Waits for all drones to reach takeoff height (by monitoring pose z).
  5. Publishes ``<drone> auctionStatus completed`` to each drone's KB,
     triggering on_auction_completed in the running KB monitor.

Assignment YAML format:
    takeoff_height: 2.0          # metres (default 2.0)
    takeoff_timeout: 30.0        # seconds to wait for takeoff (default 30)
    mission_id: 0                # MissionUpdate mission_id (default 0)

    # Waypoint catalogue — define coordinates once here.
    waypoints:
      wp_0: {x: -9.0, y:  9.0}
      wp_1: {x: -9.0, y:  6.75}
      wp_5: {x: -7.0, y:  0.0}

    # Assignments — just list waypoint names per drone.
    # Move a name from one drone's list to another to reassign it.
    assignments:
      drone0: [wp_0, wp_1]
      drone1: [wp_5]

To populate a YAML file from an existing rosbag run:
    python3 send_manual_assignments.py manual_assignments/hw.yaml --from-bag path/to/bag/

Usage (send mission):
    python3 send_manual_assignments.py manual_assignments/hw.yaml [-s] [-v]
"""

__authors__ = 'Guillermo GP-Lenza'
__copyright__ = 'Copyright (c) 2024 Universidad Politécnica de Madrid'
__license__ = 'BSD-3-Clause'

import argparse
import json
import math
import sqlite3
import sys
import threading
import time
from pathlib import Path

import yaml

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from std_msgs.msg import String
from as2_msgs.msg import MissionUpdate
from geometry_msgs.msg import PoseStamped

from utils.waypoint_markers import publish_panel_markers, publish_ground_marker, WaypointMarkerTracker
from utils.waypoint_progress import WaypointProgressTracker, REACH_DIST

TAKEOFF_REACH_MARGIN = 0.15   # metres: how close to takeoff_height counts as "reached"
SUBSCRIBER_WAIT_TIMEOUT = 10.0
FOLLOW_PATH_HEIGHT = 1.0      # z used by kb_handlers for go-to waypoints


# ── bag extraction ────────────────────────────────────────────────────────────

def _read_string_messages(db_path: str, topic: str) -> list[str]:
    """Return all String message payloads for a topic from a sqlite3 rosbag."""
    conn = sqlite3.connect(db_path)
    cur = conn.cursor()
    cur.execute("SELECT id FROM topics WHERE name = ?", (topic,))
    row = cur.fetchone()
    if row is None:
        conn.close()
        return []
    tid = row[0]
    cur.execute("SELECT data FROM messages WHERE topic_id = ? ORDER BY timestamp", (tid,))
    results = []
    for (raw,) in cur.fetchall():
        raw = bytes(raw)
        length = int.from_bytes(raw[4:8], 'little')
        results.append(raw[8:8 + length - 1].decode('utf-8', errors='replace'))
    conn.close()
    return results


def _find_db3(bag_path: str) -> str:
    p = Path(bag_path)
    dbs = list(p.glob('*.db3')) if p.is_dir() else [p] if p.suffix == '.db3' else []
    if not dbs:
        raise FileNotFoundError(f'No .db3 file found in {bag_path}')
    return str(dbs[0])


def _parse_triple(line: str) -> tuple[str, str, str] | None:
    """Parse 'subject predicate object' from a KB fact line."""
    parts = line.strip().split(None, 2)
    if len(parts) == 3:
        return parts[0], parts[1], parts[2].strip('"')
    return None


def extract_assignments_from_bag(bag_path: str) -> dict:
    """Read KB add_fact messages from a bag and return {wp_name: {x, y, drone}}."""
    db = _find_db3(bag_path)

    # Discover drone namespaces from topics present in the bag
    conn = sqlite3.connect(db)
    cur = conn.cursor()
    cur.execute("SELECT name FROM topics WHERE name LIKE '%/kb/add_fact'")
    topic_names = [r[0] for r in cur.fetchall()]
    conn.close()

    drone_ns = sorted({t.split('/')[1] for t in topic_names})
    if not drone_ns:
        raise RuntimeError('No kb/add_fact topics found in bag')

    waypoints: dict[str, dict] = {}   # wp_name → {x, y, drone}

    for ns in drone_ns:
        for msg_text in _read_string_messages(db, f'/{ns}/kb/add_fact'):
            for line in msg_text.split('\n'):
                triple = _parse_triple(line)
                if triple is None:
                    continue
                subj, pred, obj = triple
                if not subj.startswith('wp_'):
                    continue
                if pred == 'xCoord':
                    waypoints.setdefault(subj, {})['x'] = float(obj)
                elif pred == 'yCoord':
                    waypoints.setdefault(subj, {})['y'] = float(obj)
                elif pred == 'assignedTo':
                    waypoints.setdefault(subj, {})['drone'] = obj

    return waypoints


def _fmt_coord(v: float) -> str:
    """Format a coordinate as a compact decimal, dropping unnecessary trailing zeros."""
    s = f'{v:.6f}'.rstrip('0').rstrip('.')
    return '0' if s in ('', '-0') else s


def _write_yaml(f, wp_catalogue: dict, drone_assignments: dict,
                takeoff_height: float, bag_path: str) -> None:
    """Write a human-friendly YAML: one line per waypoint, plain list per drone."""
    f.write(
        f'# Assignment file generated from bag: {bag_path}\n'
        '# Edit assignments: move waypoint names between drone lists to reassign.\n'
        '# Waypoint coordinates are defined once under "waypoints:" — never duplicate them.\n\n'
    )
    f.write(f'takeoff_height: {takeoff_height}\n')
    f.write('takeoff_timeout: 30.0\n')
    f.write('mission_id: 0\n\n')

    f.write('waypoints:\n')
    for wp_name, coords in wp_catalogue.items():
        x_str = _fmt_coord(coords['x'])
        y_str = _fmt_coord(coords['y'])
        f.write(f'  {wp_name}: {{x: {x_str}, y: {y_str}}}\n')

    f.write('\nassignments:\n')
    for drone, wp_names in drone_assignments.items():
        f.write(f'  {drone}:\n')
        for name in wp_names:
            f.write(f'    - {name}\n')


def build_yaml_from_bag(bag_path: str, output_path: str,
                        takeoff_height: float = 2.0) -> None:
    """Extract waypoints from a bag and write a ready-to-edit assignment YAML."""
    print(f'[from-bag] reading {bag_path} ...')
    raw = extract_assignments_from_bag(bag_path)

    wp_catalogue: dict[str, dict] = {}
    drone_assignments: dict[str, list] = {}

    for wp_name, info in sorted(raw.items(), key=lambda kv: int(kv[0].split('_')[1])):
        x = info.get('x')
        y = info.get('y')
        drone = info.get('drone')
        if x is None or y is None or drone is None:
            print(f'  [skip] {wp_name}: incomplete facts (got {list(info.keys())})')
            continue
        wp_catalogue[wp_name] = {'x': round(x, 6), 'y': round(y, 6)}
        drone_assignments.setdefault(drone, []).append(wp_name)

    with open(output_path, 'w', encoding='utf-8') as f:
        _write_yaml(f, wp_catalogue, drone_assignments, takeoff_height, bag_path)

    drones_summary = {d: len(wps) for d, wps in drone_assignments.items()}
    print(f'[from-bag] wrote {len(wp_catalogue)} waypoints → {output_path}')
    print(f'[from-bag] original assignments: {drones_summary}')


# ── YAML loading ──────────────────────────────────────────────────────────────

def load_assignments(payload: dict) -> dict[str, list[dict]]:
    """Resolve the catalogue + name-list format into {drone: [{name,x,y}, ...]}."""
    catalogue = {
        str(k): {'x': float(v['x']), 'y': float(v['y'])}
        for k, v in payload.get('waypoints', {}).items()
    }
    assignments: dict[str, list[dict]] = {}
    for drone, entries in payload['assignments'].items():
        resolved = []
        for entry in (entries or []):
            name = str(entry)
            if name not in catalogue:
                raise KeyError(
                    f"Waypoint '{name}' listed under '{drone}' is not in the waypoints catalogue"
                )
            resolved.append({'name': name, **catalogue[name]})
        assignments[str(drone)] = resolved
    return assignments


# ── ROS2 sender ───────────────────────────────────────────────────────────────

class ManualAssignmentSender(Node):
    """Injects KB facts and triggers takeoff + auction-completion for each drone."""

    def __init__(
        self,
        assignments: dict,          # {drone_name: [{'name', 'x', 'y'}, ...]}
        waypoints_3d: list,         # [[x, y, z], ...] flat list for panels + progress
        drone_waypoints_3d: dict,   # {drone_name: [[x, y, z], ...]} for colored markers
        takeoff_height: float,
        takeoff_timeout: float,
        mission_id: int,
        use_sim_time: bool,
        no_panels: bool = False,
        panel_orientation: float = 90.0,
        arena_size_x: float = 30.0,
        arena_size_y: float = 30.0,
    ):
        super().__init__('manual_assignment_sender')
        self.set_parameters([
            rclpy.parameter.Parameter(
                'use_sim_time', rclpy.parameter.Parameter.Type.BOOL, use_sim_time
            )
        ])

        self._assignments = assignments
        self._waypoints_3d = waypoints_3d
        self._drone_waypoints_3d = drone_waypoints_3d
        self._takeoff_height = takeoff_height
        self._takeoff_timeout = takeoff_timeout
        self._mission_id = mission_id
        self._drone_names = list(assignments.keys())
        self._no_panels = no_panels
        self._panel_orientation = panel_orientation
        self._arena_size_x = arena_size_x
        self._arena_size_y = arena_size_y

        self._wp_tracker: WaypointMarkerTracker | None = None
        self._progress_tracker: WaypointProgressTracker | None = None
        self._done_event = threading.Event()

        # Current z position per drone (NaN = not yet received)
        self._pose_z: dict[str, float] = {name: float('nan') for name in self._drone_names}

        pose_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self._kb_pubs: dict = {}
        self._mission_pubs: dict = {}

        for name in self._drone_names:
            self._kb_pubs[name] = self.create_publisher(
                String, f'/{name}/kb/add_fact', 200
            )
            self._mission_pubs[name] = self.create_publisher(
                MissionUpdate, f'/{name}/mission_update', 10
            )
            self.create_subscription(
                PoseStamped,
                f'/{name}/self_localization/pose',
                self._make_pose_cb(name),
                pose_qos,
            )

    def _make_pose_cb(self, name: str):
        def _cb(msg: PoseStamped) -> None:
            p = msg.pose.position
            self._pose_z[name] = p.z
            if self._progress_tracker is not None:
                self._progress_tracker.mark_near(p.x, p.y)
                if self._wp_tracker is not None:
                    self._wp_tracker.mark_visited_near([p.x, p.y, p.z], REACH_DIST)
                if self._progress_tracker.all_visited():
                    self._done_event.set()
        return _cb

    def _reached_takeoff_height(self) -> bool:
        return all(
            not math.isnan(z) and z >= self._takeoff_height - TAKEOFF_REACH_MARGIN
            for z in self._pose_z.values()
        )

    def _wait_for_one(self, pub, label: str, name: str) -> None:
        """Wait up to SUBSCRIBER_WAIT_TIMEOUT for a single publisher to get a subscriber."""
        print(f'[{name}] waiting for {label} subscriber...')
        deadline = time.time() + SUBSCRIBER_WAIT_TIMEOUT
        while pub.get_subscription_count() == 0:
            if time.time() > deadline:
                print(
                    f'[{name}] WARNING: no {label} subscriber after '
                    f'{SUBSCRIBER_WAIT_TIMEOUT}s — is the stack running?'
                )
                return
            rclpy.spin_once(self, timeout_sec=0.05)
        print(f'[{name}] {label} ready ({pub.get_subscription_count()} connected)')

    def _wait_for_subscribers(self) -> None:
        for name, pub in self._mission_pubs.items():
            self._wait_for_one(pub, 'mission_executor', name)
        for name, pub in self._kb_pubs.items():
            self._wait_for_one(pub, 'kb/add_fact', name)

    def _write_kb_facts(self) -> None:
        """Batch-publish assignedTo / xCoord / yCoord for every assigned waypoint."""
        for name, waypoints in self._assignments.items():
            lines = []
            for wp in waypoints:
                wp_name = wp['name']
                lines.append(f"{wp_name} assignedTo {name}")
                lines.append(f'{wp_name} xCoord "{wp["x"]:.6f}"')
                lines.append(f'{wp_name} yCoord "{wp["y"]:.6f}"')
            msg = String()
            msg.data = '\n'.join(lines)
            self._kb_pubs[name].publish(msg)
            print(f'[{name}] wrote {len(waypoints)} waypoint(s) to KB: '
                  f'{[w["name"] for w in waypoints]}')

    def _send_takeoff(self) -> None:
        """Send a takeoff-only EXECUTE to every drone."""
        for name in self._drone_names:
            plan = [{'behavior': 'takeoff',
                     'args': {'height': self._takeoff_height, 'speed': 1.0}}]
            msg = MissionUpdate()
            msg.drone_id = name
            msg.mission_id = self._mission_id
            msg.action = MissionUpdate.EXECUTE
            msg.mission = json.dumps({'target': name, 'plan': plan})
            self._mission_pubs[name].publish(msg)
            print(f'[{name}] takeoff mission sent (height={self._takeoff_height}m)')

    def _wait_for_takeoff(self) -> bool:
        """Spin until all drones reach takeoff height or timeout expires."""
        print('[send_manual_assignments] waiting for all drones to reach takeoff height...')
        deadline = time.time() + self._takeoff_timeout
        while not self._reached_takeoff_height():
            if time.time() > deadline:
                still_low = [
                    f'{n}(z={self._pose_z[n]:.2f})'
                    for n in self._drone_names
                    if math.isnan(self._pose_z[n])
                    or self._pose_z[n] < self._takeoff_height - TAKEOFF_REACH_MARGIN
                ]
                print(
                    f'[send_manual_assignments] WARNING: takeoff timeout — '
                    f'drones not at height: {still_low}'
                )
                return False
            rclpy.spin_once(self, timeout_sec=0.1)
        print('[send_manual_assignments] all drones at takeoff height')
        return True

    def _trigger_auction_completed(self) -> None:
        """Publish auctionStatus completed to each drone's KB."""
        for name in self._drone_names:
            msg = String()
            msg.data = f'{name} auctionStatus completed'
            self._kb_pubs[name].publish(msg)
            print(f'[{name}] published auctionStatus completed')

    def run(self) -> None:
        self._wait_for_subscribers()

        if not self._no_panels:
            print('[send_manual_assignments] publishing ground plane marker...')
            publish_ground_marker(self, self._arena_size_x, self._arena_size_y)
            print('[send_manual_assignments] publishing solar panel markers...')
            publish_panel_markers(self, self._waypoints_3d, orientation=self._panel_orientation)
            print('[send_manual_assignments] publishing waypoint markers...')
            self._wp_tracker = WaypointMarkerTracker(self, self._drone_waypoints_3d)
            self._progress_tracker = WaypointProgressTracker(self._waypoints_3d)
            print('[send_manual_assignments] markers published')

        self._write_kb_facts()
        # Give the KB a moment to process facts before the auction-completed
        # trigger fires and on_auction_completed queries them back.
        rclpy.spin_once(self, timeout_sec=0.2)
        self._send_takeoff()
        self._wait_for_takeoff()
        self._trigger_auction_completed()
        print('[send_manual_assignments] done — KB monitor will now build go-to missions')

        if not self._no_panels:
            print('[send_manual_assignments] monitoring poses for waypoint completion...')
            while not self._done_event.is_set():
                rclpy.spin_once(self, timeout_sec=0.1)
            print('[send_manual_assignments] all waypoints visited')


# ── entry point ───────────────────────────────────────────────────────────────

def main() -> int:
    parser = argparse.ArgumentParser(
        description='Send pre-designed waypoint assignments and trigger KB-monitor go-to missions'
    )
    parser.add_argument('assignments', help='Path to the YAML assignment file')
    parser.add_argument(
        '--from-bag', metavar='BAG_PATH',
        help='Populate the YAML file from a rosbag and exit (no mission sent)',
    )
    parser.add_argument('-s', '--use-sim-time', action='store_true', default=False,
                        help='Use simulation time')
    parser.add_argument('-v', '--verbose', action='store_true', default=False,
                        help='Verbose output')
    parser.add_argument('--no-panels', action='store_true',
                        help='Skip publishing solar panel / waypoint markers to the AR overlay')
    args = parser.parse_args()

    if args.from_bag:
        build_yaml_from_bag(args.from_bag, args.assignments)
        return 0

    with open(args.assignments, 'r', encoding='utf-8') as f:
        payload = yaml.safe_load(f)

    takeoff_height = float(payload.get('takeoff_height', 2.0))
    takeoff_timeout = float(payload.get('takeoff_timeout', 30.0))
    mission_id = int(payload.get('mission_id', 0))
    panel_orientation = float(payload.get('panel_orientation', 90.0))

    assignments = load_assignments(payload)

    # Per-drone dict for colored markers, and flat list for panels + progress tracker
    drone_waypoints_3d = {
        name: [[wp['x'], wp['y'], 1.0] for wp in wps]
        for name, wps in assignments.items()
    }
    waypoints_3d = [wp for wps in drone_waypoints_3d.values() for wp in wps]

    # Compute arena bounds from waypoint positions
    _margin = 4.0
    if waypoints_3d:
        _xs = [w[0] for w in waypoints_3d]
        _ys = [w[1] for w in waypoints_3d]
        arena_size_x = max(_xs) - min(_xs) + _margin
        arena_size_y = max(_ys) - min(_ys) + _margin
    else:
        arena_size_x = arena_size_y = 30.0

    if args.verbose:
        for name, wps in assignments.items():
            print(f'  {name}: {len(wps)} waypoint(s) — {[w["name"] for w in wps]}')

    rclpy.init()

    node = ManualAssignmentSender(
        assignments=assignments,
        waypoints_3d=waypoints_3d,
        drone_waypoints_3d=drone_waypoints_3d,
        takeoff_height=takeoff_height,
        takeoff_timeout=takeoff_timeout,
        mission_id=mission_id,
        use_sim_time=args.use_sim_time,
        no_panels=args.no_panels,
        panel_orientation=panel_orientation,
        arena_size_x=arena_size_x,
        arena_size_y=arena_size_y,
    )
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()

    return 0


if __name__ == '__main__':
    sys.exit(main())
