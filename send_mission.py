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

"""Coverage-planner mission sender with auction-based task allocation.

Loads a YAML mission file, runs MissionInterpreter.planner() (which uses
swarm_pylib internally) to generate coverage waypoints, then sends each
drone a MissionUpdate: drone0 takes off and runs an auction with all planned
waypoints as elements; the rest of the swarm takes off and bids.

YAML mission format is the same used by mission_executor.py.

Usage:
    python3 send_mission.py missions/two_drones_area_coverage.yaml [-s] [-v]
"""

__authors__ = 'Guillermo GP-Lenza'
__copyright__ = 'Copyright (c) 2024 Universidad Politécnica de Madrid'
__license__ = 'BSD-3-Clause'

import argparse
import json
import math
import os
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import yaml

import rclpy
from rclpy.node import Node
from as2_msgs.msg import MissionUpdate
from std_msgs.msg import String

from as2_interface.mission_manager import MissionInterpreter
from utils.waypoint_markers import publish_panel_markers, publish_ground_marker, WaypointMarkerTracker
from utils.waypoint_progress import WaypointProgressTracker, collect_waypoints, REACH_DIST

# After full first-pass coverage, how long to wait for queued panel re-inspections
REINSPECT_GRACE_S = 60.0

POSE_TIMEOUT = 10.0


def read_initial_positions(names: list, use_sim_time: bool, verbose: bool) -> dict:
    from as2_python_api.drone_interface import DroneInterface

    interfaces = {
        name: DroneInterface(drone_id=name, use_sim_time=use_sim_time, verbose=verbose)
        for name in names
    }

    def _has_pose(iface):
        return not any(math.isnan(v) for v in iface.position)

    deadline = time.time() + POSE_TIMEOUT
    pending = set(names)
    while pending and time.time() < deadline:
        pending = {n for n in pending if not _has_pose(interfaces[n])}
        if pending:
            time.sleep(0.1)

    if pending:
        raise RuntimeError(f"Timed out waiting for pose from: {', '.join(pending)}")

    positions = {name: list(interfaces[name].position) for name in names}

    for iface in interfaces.values():
        iface.shutdown()

    return positions



def plan_waypoints(payload: dict, initial_positions: dict) -> list:
    """Run the coverage planner and return the flat waypoint list."""
    use_cartesian = bool(payload.get('use_cartesian_coordinates', False))
    max_wp_distance = payload.get('max_wp_distance')
    if max_wp_distance is not None:
        max_wp_distance = float(max_wp_distance)
    filter_collinear = bool(payload.get('filter_collinear', False))
    _, mission = MissionInterpreter.planner(
        0, payload, use_cartesian, initial_positions, max_wp_distance, filter_collinear
    )
    return collect_waypoints(mission)


def extract_panel_params(payload: dict) -> tuple[float, float, float]:
    """Return (panel_orientation, arena_size_x, arena_size_y) from a mission payload."""
    panel_orientation = 90.0
    for layer in payload.get('layers', []):
        if layer.get('name') == 'Area' and 'orientation' in layer:
            panel_orientation = float(layer['orientation'])
            break
    _xs = [v[0] for l in payload.get('layers', []) if l.get('name') == 'Area'
           for v in l.get('values', [])]
    _ys = [v[1] for l in payload.get('layers', []) if l.get('name') == 'Area'
           for v in l.get('values', [])]
    _margin = 4.0
    arena_size_x = (max(_xs) - min(_xs) + _margin) if _xs else 30.0
    arena_size_y = (max(_ys) - min(_ys) + _margin) if _ys else 30.0
    return panel_orientation, arena_size_x, arena_size_y


def build_auction_mission(uav_names: list, takeoff_height: float, waypoints: list) -> dict:
    """Build per-drone plans.

    drone0 (auctioneer): takeoff + auction over all coverage waypoints.
    All other drones: takeoff only (they participate as bidders).
    """
    elements = [
        {
            'name': f'wp_{i}',
            'feature_names': ['x', 'y', 'z'],
            'features': [wp[0], wp[1], wp[2]],
        }
        for i, wp in enumerate(waypoints)
    ]

    plans = {}
    auctioneer = uav_names[0]
    for name in uav_names:
        plan = [{'behavior': 'takeoff', 'args': {'height': takeoff_height, 'speed': 1.0}}]
        if name == auctioneer:
            plan.append({
                'behavior': 'auction',
                'args': {
                    'name': 'coverage_allocation',
                    'auction_type': 'coordinate_item',
                    'bidders': list(uav_names),
                    'elements': elements,
                },
            })
        plans[name] = plan

    return plans


class MissionSender(Node):
    """Publishes EXECUTE missions built from the coverage planner + auction."""

    def __init__(self, plans: dict, waypoints: list, drone_names: list,
                 mission_id: int = 0, use_sim_time: bool = False, no_panels: bool = False,
                 panel_orientation: float = 90.0,
                 arena_size_x: float = 30.0, arena_size_y: float = 30.0,
                 stall_timeout: float = 0.0, initial_routes: dict | None = None,
                 takeoff_height: float = 2.0):
        super().__init__('mission_sender')
        self.set_parameters([
            rclpy.parameter.Parameter(
                'use_sim_time', rclpy.parameter.Parameter.Type.BOOL, use_sim_time
            )
        ])
        self._mission_id = mission_id
        self._plans = plans
        self._waypoints = waypoints
        self._drone_names = drone_names
        self._no_panels = no_panels
        self._panel_orientation = panel_orientation
        self._arena_size_x = arena_size_x
        self._arena_size_y = arena_size_y
        self._wp_tracker = None
        self._progress_tracker: WaypointProgressTracker | None = None
        self._done_event = threading.Event()
        # >0: also finish when no new waypoint is visited for this many seconds
        # (no-recovery runs, where a failed drone's waypoints are never covered)
        self._stall_timeout = stall_timeout
        self._last_new_visit: float | None = None
        # Drones reported failed on any KB; with none left the mission can never
        # finish, so run() gives up instead of waiting for the batch timeout.
        self._failed: set = set()
        # Panel re-inspections ('<wp> panelStatus anomaly') not yet re-flown: the
        # run is complete only once they are (see _on_pose).
        self._pending_reinsp: dict = {}
        self._seen_anomalies: set = set()
        self._coords: dict = {}
        self._wp_xy: dict = {}
        self._all_visited_at: float | None = None
        self._pubs = {
            drone: self.create_publisher(MissionUpdate, f'/{drone}/mission_update', 10)
            for drone in plans
        }
        self._initial_routes = initial_routes
        self._takeoff_height = takeoff_height
        self._kb_pubs = ({d: self.create_publisher(String, f'/{d}/kb/add_fact', 200)
                          for d in drone_names} if initial_routes else {})

    def _on_pose(self, msg, drone: str = ''):
        if self._progress_tracker is None:
            return
        p = msg.pose.position
        if self._progress_tracker.mark_near(p.x, p.y):
            self._last_new_visit = time.monotonic()
        if self._wp_tracker is not None:
            self._wp_tracker.mark_visited_near([p.x, p.y, p.z], REACH_DIST)
        for wp, away in list(self._pending_reinsp.items()):
            xy = self._wp_xy.get(wp)
            if not xy:
                continue
            # a drone hovering over the panel when the anomaly fires has not
            # re-inspected it: it must leave the panel and come back
            if (p.x - xy[0]) ** 2 + (p.y - xy[1]) ** 2 > REACH_DIST ** 2:
                away.add(drone)
            elif drone in away:
                del self._pending_reinsp[wp]
        if self._progress_tracker.all_visited():
            # A re-inspected panel already counts as visited, so the coverage alone
            # would end the run while a re-visit is still queued (often at the end
            # of the winner's route). Wait for it, within a grace period, so a
            # re-inspection that is never flown still lets the run finish.
            if self._all_visited_at is None:
                self._all_visited_at = time.monotonic()
            if not self._pending_reinsp:
                self._done_event.set()
            elif time.monotonic() - self._all_visited_at > REINSPECT_GRACE_S:
                print(f'[send_mission] re-inspection(s) {sorted(self._pending_reinsp)} not flown '
                      f'{REINSPECT_GRACE_S:.0f} s after full coverage — finishing')
                self._pending_reinsp.clear()
                self._done_event.set()

    def _on_fact(self, msg) -> None:
        for line in msg.data.split('\n'):
            p = line.split()
            if len(p) >= 3 and p[1] == 'droneStatus' and p[2] == 'failed':
                self._failed.add(p[0])
            elif len(p) >= 3 and p[1] in ('xCoord', 'yCoord'):
                self._coords.setdefault(p[0], {})[p[1]] = float(p[2].strip('"'))
                c = self._coords[p[0]]
                if 'xCoord' in c and 'yCoord' in c:
                    self._wp_xy[p[0]] = (c['xCoord'], c['yCoord'])
            elif len(p) >= 3 and p[1] == 'panelStatus' and p[2] == 'anomaly':
                # broadcast to every drone's KB: register each anomaly once
                if p[0] not in self._seen_anomalies:
                    self._seen_anomalies.add(p[0])
                    self._pending_reinsp[p[0]] = set()  # drones seen away from it since

    def _assign_initial_routes(self) -> None:
        """Write the precomputed routes to each drone's KB as a finished allocation
        (assignedTo, coordinates and the oracle's pathRank, so on_auction_completed
        follows the route as given), wait for takeoff, then trigger it."""
        from geometry_msgs.msg import PoseStamped
        from rclpy.qos import qos_profile_sensor_data
        # = ORACLE_RANK_PREFIX in config/kb_handlers_reauction_colaware.py, whose
        # on_auction_completed follows ranks with this prefix in 'oracle' mode
        ORACLE_RANK_PREFIX = '999999'
        pts = self._initial_routes['points']
        for d, route in self._initial_routes['routes'].items():
            lines = []
            for k, wp in enumerate(route):
                lines += [f'{wp} assignedTo {d}', f'{wp} xCoord "{pts[wp][0]:.6f}"',
                          f'{wp} yCoord "{pts[wp][1]:.6f}"',
                          f'{wp} pathRank "{ORACLE_RANK_PREFIX}{0:06d}{k:06d}"']
            self._kb_pubs[d].publish(String(data='\n'.join(lines)))
            print(f'[{d}] initial route: {len(route)} waypoints')
        z = {d: float('nan') for d in self._drone_names}
        for d in self._drone_names:
            self.create_subscription(
                PoseStamped, f'/{d}/self_localization/pose',
                lambda m, _d=d: z.__setitem__(_d, m.pose.position.z), qos_profile_sensor_data)
        deadline = time.time() + 60.0
        while time.time() < deadline and not all(v >= self._takeoff_height - 0.3 for v in z.values()):
            rclpy.spin_once(self, timeout_sec=0.1)
        for d in self._drone_names:
            self._kb_pubs[d].publish(String(data=f'{d} auctionStatus completed'))
        print('[send_mission] initial routes assigned, auctionStatus completed published')

    def run(self) -> bool:
        from geometry_msgs.msg import PoseStamped
        from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

        timeout = 10.0
        for drone_id, pub in self._pubs.items():
            print(f'[{drone_id}] waiting for mission_executor subscriber...')
            deadline = time.time() + timeout
            while pub.get_subscription_count() == 0:
                if time.time() > deadline:
                    print(
                        f'[{drone_id}] WARNING: no subscriber after {timeout}s — '
                        'is mission_executor running for this drone?'
                    )
                    break
                rclpy.spin_once(self, timeout_sec=0.05)
            print(f'[{drone_id}] subscriber ready ({pub.get_subscription_count()} connected)')

        if not self._no_panels:
            print('[send_mission] publishing ground plane marker...')
            publish_ground_marker(self, self._arena_size_x, self._arena_size_y)
            print('[send_mission] publishing solar panel markers...')
            publish_panel_markers(self, self._waypoints, orientation=self._panel_orientation)
            print('[send_mission] panel markers published')
            print('[send_mission] publishing waypoint markers...')
            self._wp_tracker = WaypointMarkerTracker(self, self._waypoints)
            self._progress_tracker = WaypointProgressTracker(self._waypoints)
            print('[send_mission] waypoint markers published')

            pose_qos = QoSProfile(
                reliability=QoSReliabilityPolicy.BEST_EFFORT,
                history=QoSHistoryPolicy.KEEP_LAST,
                depth=1,
            )
            for name in self._drone_names:
                self.create_subscription(
                    PoseStamped,
                    f'/{name}/self_localization/pose',
                    lambda m, _n=name: self._on_pose(m, _n),
                    pose_qos,
                )
                self.create_subscription(String, f'/{name}/kb/add_fact', self._on_fact, 10)

        print('[send_mission] sending mission plans to drones...')
        for drone_id, plan in self._plans.items():
            msg = MissionUpdate()
            msg.drone_id = drone_id
            msg.mission_id = self._mission_id
            msg.action = MissionUpdate.EXECUTE
            msg.mission = json.dumps({'target': drone_id, 'plan': plan})
            self._pubs[drone_id].publish(msg)
            self.get_logger().info(
                f'[{drone_id}] sent: {[step["behavior"] for step in plan]}'
            )

        if self._initial_routes:
            self._assign_initial_routes()

        if not self._no_panels:
            print('[send_mission] monitoring poses for waypoint completion...')
            while not self._done_event.is_set():
                rclpy.spin_once(self, timeout_sec=0.1)
                if (self._stall_timeout > 0 and self._last_new_visit is not None
                        and time.monotonic() - self._last_new_visit > self._stall_timeout):
                    n_fin, n_tot = self._progress_tracker.progress()
                    print(f'[send_mission] no new waypoint for {self._stall_timeout:.0f}s — '
                          f'finishing with {n_fin}/{n_tot} visited')
                    return True
                if set(self._drone_names) <= self._failed:
                    print('[send_mission] every drone has failed — mission cannot finish')
                    return False
            print('[send_mission] all waypoints visited')
        return True


def main() -> int:
    parser = argparse.ArgumentParser(
        description='Coverage-planner mission sender with auction-based task allocation'
    )
    parser.add_argument('mission', help='Path to the YAML mission file')
    parser.add_argument('-s', '--use-sim-time', action='store_true', default=False,
                        help='Use simulation time')
    parser.add_argument('-v', '--verbose', action='store_true', default=False,
                        help='Verbose drone interface output')
    parser.add_argument('--no-panels', action='store_true',
                        help='Skip publishing solar panel markers to the AR overlay')
    parser.add_argument('--initial-routes', type=Path, default=None,
                        help='JSON from oracle/precompute_initial_routes.py: skip the initial '
                             'auction and give each drone these routes, in this order')
    parser.add_argument('--stall-timeout', type=float, default=0.0,
                        help='Finish when no new waypoint is visited for this many seconds '
                             '(0 = wait for full coverage; used by no-recovery runs)')
    args = parser.parse_args()

    with open(args.mission, 'r', encoding='utf-8') as f:
        payload = yaml.safe_load(f)

    takeoff_height = float(payload.get('takeoff_height', 2.0))
    uav_names = [str(u) for u in payload['uavList']]

    rclpy.init()

    print('[send_mission] reading initial drone positions...')
    initial_positions = read_initial_positions(uav_names, args.use_sim_time, args.verbose)
    print(f'[send_mission] positions: {initial_positions}')

    print('[send_mission] running coverage planner...')
    waypoints = plan_waypoints(payload, initial_positions)
    print(f'[plan] {len(waypoints)} unique coverage waypoints for {len(uav_names)} drones')

    panel_orientation, arena_size_x, arena_size_y = extract_panel_params(payload)

    routes = json.loads(args.initial_routes.read_text()) if args.initial_routes else None
    if routes is None:
        plans = build_auction_mission(uav_names, takeoff_height, waypoints)
    else:
        print(f'[plan] initial routes from {args.initial_routes} '
              f'(max route {routes["max_route_m"]:.1f} m), no initial auction')
        plans = {n: [{'behavior': 'takeoff', 'args': {'height': takeoff_height, 'speed': 1.0}}]
                 for n in uav_names}

    node = MissionSender(plans, waypoints, drone_names=uav_names, mission_id=0,
                         use_sim_time=args.use_sim_time, no_panels=args.no_panels,
                         panel_orientation=panel_orientation,
                         arena_size_x=arena_size_x, arena_size_y=arena_size_y,
                         stall_timeout=args.stall_timeout,
                         initial_routes=routes, takeoff_height=takeoff_height)
    try:
        ok = node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()

    print('Missions sent')
    return 0 if ok else 2


if __name__ == '__main__':
    sys.exit(main())
