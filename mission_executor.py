import argparse
import json
import math
import os
import random
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import yaml

from as2_interface.mission_manager import MissionInterpreter
from swarm_pylib.swarm_pylib import Swarm
from utils.waypoint_progress import collect_waypoints
from utils.waypoint_markers import publish_panel_markers, publish_ground_marker, WaypointMarkerTracker

GROUND_Z = 0.1
POSE_TIMEOUT = 10.0
WAYPOINT_REACH_DIST = 0.5  # metres: drone is considered to have visited a waypoint within this radius
PANEL_BUSY_DIST = 0.4  # metres: a panel this close (xy) to a drone is "under" it


def _wp_key(wp: list) -> tuple:
    return (round(float(wp[0]), 2), round(float(wp[1]), 2))


def _max_route_length(start: dict, routes: dict) -> float:
    """C_w of Luna et al. (Eq. 10): length of the longest route, from each drone's pose."""
    best = 0.0
    for name, route in routes.items():
        prev, length = start[name], 0.0
        for pt, _ in route:
            length += math.dist(prev, pt)
            prev = pt
        best = max(best, length)
    return best


def build_flight_plan(mission: dict, takeoff_height: float) -> dict:
    flight = {}
    for uav, legs in mission.items():
        waypoints = []
        for leg in legs:
            speed = float(leg["speed"])
            if leg["name"] == "LandPoint":
                continue
            for point in leg["values"]:
                if float(point[2]) <= GROUND_Z:
                    continue
                waypoints.append(([float(point[0]), float(point[1]), float(point[2])], speed))
        flight[uav] = {"takeoff_height": takeoff_height, "waypoints": waypoints}
    return flight


# PlatformStatus states in which an idle drone is on the ground and accepts takeoff
GROUNDED_STATES = (0, 1)  # DISARMED, LANDED
TAKING_OFF, FLYING = 2, 3


def build_drone_plan(takeoff_height: float, waypoints: list) -> list:
    steps = [{"behavior": "takeoff", "args": {"height": takeoff_height, "speed": 1.0}}]
    for goal, speed in waypoints:
        steps.append({"behavior": "go_to", "args": {
            "x": goal[0], "y": goal[1], "z": goal[2], "speed": float(speed)
        }})
    steps.append({"behavior": "land", "args": {"speed": 0.5}})
    return steps


def _nearest_speed(pt: list, positions: list, speeds: list) -> float:
    """Return the speed of the waypoint in positions closest to pt."""
    best_spd = speeds[0]
    best_d = float('inf')
    for pos, spd in zip(positions, speeds):
        d = sum((a - b) ** 2 for a, b in zip(pt, pos))
        if d < best_d:
            best_d = d
            best_spd = spd
    return best_spd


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


class MissionExecutorNode:
    """Long-running ROS 2 node that:
    - Sends the initial coverage missions via MissionUpdate.EXECUTE.
    - Tracks each drone's position against its waypoint list.
    - When a failure-injection condition is met, stops the failed drone,
      pauses survivors, replans with swarm_pylib, and sends new missions.
    """

    def __init__(self, flight: dict, failure_cfg: dict, takeoff_height: float, use_sim_time: bool,
                 wp_tracker=None, panel_failure_cfg: list = None, use_powell: bool = False,
                 replan: str = 'full', replan_phi: float = math.inf,
                 coverage_wps: list = None):
        import rclpy
        from rclpy.node import Node
        from as2_msgs.msg import MissionUpdate
        from geometry_msgs.msg import PoseStamped
        from as2_msgs.msg import PlatformInfo

        self._MissionUpdate = MissionUpdate
        self._flight = flight
        self._use_powell = use_powell
        # Type I recovery: 'full' = Luna et al. 2024 §4.5 (concatenate every unvisited
        # waypoint and re-split among survivors), 'local' = only the failed drone's
        # waypoints are split, 'none' = not reassigned (lower bound).
        self._replan = replan
        self._replan_phi = replan_phi
        self._failure_cfg = failure_cfg  # {drone_name: {'at_waypoint': N} or {'at_progress': 0.3} or {'delay': T}}
        self._panel_failure_cfg = panel_failure_cfg or []  # [{'delay': float, 'lookback': int}, ...]
        self._takeoff_height = takeoff_height
        self._mission_start_time: float | None = None

        class _Node(Node):
            pass

        self._node = _Node('mission_executor')
        self._node.set_parameters([
            rclpy.parameter.Parameter(
                'use_sim_time', rclpy.parameter.Parameter.Type.BOOL, use_sim_time
            )
        ])

        self._lock = threading.Lock()

        # Per-drone waypoint tracking
        self._wp_pos = {name: [list(wp[0]) for wp in plan['waypoints']]
                        for name, plan in flight.items()}
        self._wp_spd = {name: [float(wp[1]) for wp in plan['waypoints']]
                        for name, plan in flight.items()}
        self._next_wp = {name: 0 for name in flight}
        self._cur_pos = {name: [0.0, 0.0, 0.0] for name in flight}
        self._platform_state = {name: None for name in flight}  # PlatformStatus.state
        self._active = set(flight.keys())
        self._failed: set = set()          # every drone that has ever failed
        self._pending_failed: set = set()  # failed since the last _do_replan
        self._failure_event  = threading.Event()
        self._done_event     = threading.Event()
        self._reinspect_event = threading.Event()
        self._pending_reinspect: list = []  # queued {'lookback': int} configs, in trigger order
        self._total_wps     = sum(len(wps) for wps in self._wp_pos.values())
        # Progress for failure injection: coverage waypoints (no transit points)
        # visited by pose, measured exactly like failure_injector.py / send_mission.py
        # (utils.waypoint_progress), so at_progress means the same for every method.
        from utils.waypoint_progress import WaypointProgressTracker
        self._progress_tracker = (WaypointProgressTracker(coverage_wps)
                                  if coverage_wps else None)
        # Position of each coverage waypoint in the initial global route (drone
        # routes concatenated in plan order), used to rebuild the concatenated
        # unvisited route on a full repartition.
        self._global_index: dict = {}
        for _name, _plan in flight.items():
            for _wp in _plan['waypoints']:
                self._global_index.setdefault(_wp_key(_wp[0]), len(self._global_index))
        self._visited_wps   = 0
        self._visited_history: list = []  # [(drone_name, [x, y, z]), ...] in visit order
        self._wp_tracker = wp_tracker

        self._pubs = {
            name: self._node.create_publisher(MissionUpdate, f'/{name}/mission_update', 10)
            for name in flight
        }
        # Which panel each re-inspection targets and who flies it, recorded in the bag
        # for the T_reinsp metric (the decentralized methods leave it in the KB)
        from std_msgs.msg import String
        self._String = String
        self._reinsp_pub = self._node.create_publisher(String, '/panel_reinspection', 10)

        from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
        pose_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1
        )
        for name in flight:
            self._node.create_subscription(
                PoseStamped,
                f'/{name}/self_localization/pose',
                self._make_pose_cb(name),
                pose_qos
            )
            self._node.create_subscription(
                PlatformInfo,
                f'/{name}/platform/info',
                self._make_platform_cb(name),
                10
            )

    def _make_platform_cb(self, name: str):
        def _cb(msg):
            with self._lock:
                self._platform_state[name] = msg.status.state
        return _cb

    def _make_pose_cb(self, name: str):
        def _cb(msg):
            pos = [msg.pose.position.x, msg.pose.position.y, msg.pose.position.z]
            with self._lock:
                self._cur_pos[name] = pos
                if self._progress_tracker is not None:
                    self._progress_tracker.mark_near(pos[0], pos[1])
                # Advance the waypoint counter while the drone is within reach of the next waypoint
                while self._next_wp[name] < len(self._wp_pos[name]):
                    wp = self._wp_pos[name][self._next_wp[name]]
                    dist = math.sqrt(sum((a - b) ** 2 for a, b in zip(pos, wp)))
                    if dist < WAYPOINT_REACH_DIST:
                        visited_idx = self._next_wp[name]
                        self._next_wp[name] += 1
                        self._visited_wps += 1
                        self._visited_history.append((name, list(wp)))
                        drone_total = len(self._wp_pos[name])
                        print(
                            f'[{name}] waypoint {visited_idx + 1}/{drone_total} visited'
                            f'  —  fleet {self._visited_wps}/{self._total_wps}',
                            flush=True,
                        )
                        if self._wp_tracker:
                            self._wp_tracker.mark_visited_near(list(wp), WAYPOINT_REACH_DIST)
                    else:
                        break
                if (self._total_wps > 0
                        and all(self._next_wp[n] >= len(self._wp_pos[n])
                                for n in self._active)):
                    self._done_event.set()
                # Check failure-injection condition. Each drone can only fail once, but
                # different drones may fail at different times — every new failure
                # re-triggers a replan rather than only the first one being handled.
                fail = self._failure_cfg.get(name)
                if fail and name not in self._failed:
                    if 'delay' in fail:
                        fire = (self._mission_start_time is not None and
                                time.time() - self._mission_start_time >= float(fail['delay']))
                    elif 'at_progress' in fail:
                        fire = self._progress() >= float(fail['at_progress'])
                    else:
                        fire = self._next_wp[name] >= fail['at_waypoint']
                    if fire:
                        print(f'[failure] {name} fails at progress {self._progress():.0%}',
                              flush=True)
                        self._failed.add(name)
                        self._pending_failed.add(name)
                        self._failure_event.set()
                # Progress-triggered panel anomalies (seeded schedule)
                for cfg in self._panel_failure_cfg:
                    if ('at_progress' in cfg and not cfg.get('_fired')
                            and self._progress() >= float(cfg['at_progress'])):
                        cfg['_fired'] = True
                        print(f'[reinspect] panel anomaly at progress {self._progress():.0%}',
                              flush=True)
                        self._pending_reinspect.append(cfg)
                        self._reinspect_event.set()
        return _cb

    def _idle(self, name: str) -> bool:
        """True once a drone has visited all its waypoints: it is landing or landed
        (call under lock). Such a drone must not be paused: PAUSE interrupts the land
        behavior and leaves the platform FSM stuck in LANDING, rejecting every later
        takeoff, go_to and land, so the mission never completes."""
        return self._next_wp[name] >= len(self._wp_pos[name])

    def _taking_off(self, name: str) -> bool:
        """True while the platform FSM is in TAKING_OFF (call under lock). Like a land,
        a takeoff must not be paused or reset: cancelling it leaves the FSM in EMERGENCY."""
        return self._platform_state[name] == TAKING_OFF

    def _send_when_settled(self, name: str, steps: list, idle: bool,
                           timeout: float = 60.0) -> None:
        """Publish a new plan (starting with takeoff) once the drone's land (idle drone)
        or takeoff has finished.

        Waits for the platform FSM to reach LANDED/DISARMED (or FLYING after a takeoff),
        not for a low altitude: the land behavior is still running near the ground, and
        the EXECUTE resets the mission interpreter, which cancels that land or takeoff and
        leaves the FSM in EMERGENCY (then takeoff and every go_to are rejected and the
        mission never completes)."""
        target = GROUNDED_STATES if idle else (FLYING,)
        def _wait_and_send():
            deadline = time.time() + timeout
            state = None
            while time.time() < deadline:
                with self._lock:
                    state = self._platform_state[name]
                if state in target:
                    break
                time.sleep(0.2)
            else:
                print(f'[{name}] still not settled after {timeout:.0f}s (state {state})',
                      flush=True)
            time.sleep(1.0)  # let the land/takeoff behavior report its result first
            print(f'[{name}] settled (state {state}), sending new plan', flush=True)
            self._publish(name, self._MissionUpdate.EXECUTE, steps)
        threading.Thread(target=_wait_and_send, daemon=True).start()

    def _progress(self) -> float:
        """Fraction of the coverage waypoints visited so far (call under lock)."""
        if self._progress_tracker is None:
            return 0.0
        n, tot = self._progress_tracker.progress()
        return n / tot if tot else 0.0

    def _publish(self, name: str, action: int, steps: list = None) -> None:
        msg = self._MissionUpdate()
        msg.drone_id = name
        msg.mission_id = 0
        msg.action = action
        if steps is not None:
            msg.mission = json.dumps({'target': name, 'plan': steps})
        self._pubs[name].publish(msg)

    def _do_replan(self) -> None:
        """Redistribute the waypoints of drones that have newly failed since the
        last call. Safe to call repeatedly — one call per batch of failures, so
        several drones failing at different times each get their own replan
        instead of only the first one being handled.
        """
        with self._lock:
            newly_failed = sorted(self._pending_failed)
            self._pending_failed.clear()
            self._failure_event.clear()
            survivors = sorted(self._active - self._failed)
            idle = {n for n in survivors if self._idle(n)}
            busy = idle | {n for n in survivors if self._taking_off(n)}

        if not newly_failed:
            return

        if not survivors:
            print('[replan] no survivors — cannot redistribute')
            return

        # 1. Stop the newly failed drones, pause survivors (hover)
        for name in newly_failed:
            self._publish(name, self._MissionUpdate.STOP)
        for name in survivors:
            if name not in busy:
                self._publish(name, self._MissionUpdate.PAUSE)
        print(f'[replan] stopped {newly_failed}, paused {sorted(set(survivors) - busy)}'
              + (f', idle (landing/landed) {sorted(idle)}' if idle else ''))

        time.sleep(0.3)  # let drones stabilise before reading their poses

        with self._lock:
            # Collect remaining (unvisited) waypoints from the newly failed drones
            remaining_positions: list = []
            remaining_speeds: list = []
            for name in newly_failed:
                idx = self._next_wp[name]
                remaining_positions.extend(self._wp_pos[name][idx:])
                remaining_speeds.extend(self._wp_spd[name][idx:])

            # Snapshot survivors' own remaining waypoints and current positions
            survivor_own = {
                s: [(self._wp_pos[s][j], self._wp_spd[s][j])
                    for j in range(self._next_wp[s], len(self._wp_pos[s]))]
                for s in survivors
            }
            cur = {s: list(self._cur_pos[s]) for s in survivors}

        speed_pos = remaining_positions + [wp[0] for s in survivors for wp in survivor_own[s]]
        speed_val = remaining_speeds + [wp[1] for s in survivors for wp in survivor_own[s]]

        def _with_speed(points: list) -> list:
            return [(list(pt), _nearest_speed(pt, speed_pos, speed_val)) for pt in points]

        # W_O: survivors keep their own remaining route; the failed drones'
        # waypoints are split among them and appended (previous behaviour).
        if remaining_positions and self._replan != 'none':
            share = self._binpat_split(survivors, cur, remaining_positions)
        else:
            share = [[] for _ in survivors]
        w_old = {name: survivor_own[name] + _with_speed(share[i])
                 for i, name in enumerate(survivors)}
        chosen = w_old

        if self._replan == 'full':
            # W_N: concatenate every unvisited waypoint in the original global route
            # order (Luna Fig. 9b) and re-split it with Powell-BINPAT (Fig. 9c).
            unvisited = remaining_positions + [wp[0] for s in survivors for wp in survivor_own[s]]
            unvisited.sort(key=lambda p: self._global_index.get(_wp_key(p), math.inf))
            split = (self._binpat_split(survivors, cur, unvisited) if unvisited
                     else [[] for _ in survivors])
            w_new = {name: _with_speed(split[i]) for i, name in enumerate(survivors)}
            c_old = _max_route_length(cur, w_old)
            c_new = _max_route_length(cur, w_new)
            ratio = c_old / c_new if c_new > 0 else math.inf
            # Eq. 11 of Luna et al.: W_N is executed only if C(W_O) / C(W_N) <= phi
            adopt = ratio <= self._replan_phi
            print(f'[replan] full repartition: C(W_O)={c_old:.1f} m  C(W_N)={c_new:.1f} m  '
                  f'ratio={ratio:.3f}  phi={self._replan_phi}  -> '
                  f'{"W_N" if adopt else "W_O"}', flush=True)
            if adopt:
                chosen = w_new
        elif self._replan == 'none':
            print(f'[replan] no recovery: {len(remaining_positions)} waypoints dropped',
                  flush=True)
        else:
            print(f'[replan] local: redistributing {len(remaining_positions)} waypoints '
                  f'among {survivors}', flush=True)

        # 3. Build new plans, update waypoint tracking, then publish
        new_plans = {}
        for name in survivors:
            combined = chosen[name]
            new_plans[name] = (combined, build_drone_plan(self._takeoff_height, combined))
            print(f'[replan] {name}: {len(combined)} waypoints '
                  f'(had {len(survivor_own[name])} own)', flush=True)

        with self._lock:
            self._active -= set(newly_failed)
            for name, (combined, _) in new_plans.items():
                self._wp_pos[name]  = [list(wp[0]) for wp in combined]
                self._wp_spd[name]  = [float(wp[1]) for wp in combined]
                self._next_wp[name] = 0
            self._total_wps = sum(len(self._wp_pos[n]) for n in self._active)
            if self._total_wps == 0:
                self._done_event.set()

        for name, (combined, steps) in new_plans.items():
            if name not in busy:
                self._publish(name, self._MissionUpdate.EXECUTE, steps)
            elif name not in idle or combined:
                self._send_when_settled(name, steps, idle=name in idle)

    def _binpat_split(self, survivors: list, cur: dict, path: list) -> list:
        """Split `path` (in order) among survivors with (Powell-)BINPAT from their poses."""
        uavs_state = {s: {'initial_position': cur[s], 'last_position': cur[s]}
                      for s in survivors}
        init_list, last_list, w_list = Swarm.data_input_process(uavs_state, None)
        return Swarm.distribute_path('binpat', init_list, last_list, path, w_list,
                                     use_powell=self._use_powell)

    def _lookback_reinspect(self, history_snap: list, active: list, remaining_own: dict):
        """Legacy re-inspection: the drone that most recently visited a waypoint
        re-flies its own waypoints among the last `lookback` fleet visits."""
        reinspect_drone = None
        for drone_name, _ in reversed(history_snap):
            if drone_name in active:
                reinspect_drone = drone_name
                break
        if reinspect_drone is None:
            reinspect_drone = active[0]

        # Collect reinspect positions for that drone (in visit order).
        # Use the snapshotted remaining_own for speed lookup — avoids a live-dict race.
        snap_positions = [wp[0] for wp in remaining_own[reinspect_drone]]
        snap_speeds    = [wp[1] for wp in remaining_own[reinspect_drone]]
        reinspect_pts = [
            (list(pos), _nearest_speed(pos, snap_positions, snap_speeds) if snap_positions
             else 2.0)
            for drone_name, pos in history_snap
            if drone_name == reinspect_drone
        ]
        print(f'[reinspect] {reinspect_drone} will re-visit {len(reinspect_pts)} waypoint(s)', flush=True)
        return reinspect_drone, reinspect_pts + remaining_own[reinspect_drone]

    def _scheduled_reinspect(self, cfg: dict, active: list, busy: set, idle: set,
                             remaining_own: dict):
        """Re-inspect the seeded schedule's panel, as the decentralized methods do.

        Same panel rule as failure_injector._resolve_scheduled_panel: the scheduled
        panel if it has been inspected, else the inspected panel nearest to it. The
        panel goes to the drone (and route position) with the cheapest insertion.
        """
        sx, sy, sz = (float(c) for c in cfg['xyz'])
        with self._lock:
            visited = self._progress_tracker.visited_points() if self._progress_tracker else []
            cur = {n: list(self._cur_pos[n]) for n in active}
        d2 = lambda p: (p[0] - sx) ** 2 + (p[1] - sy) ** 2
        # Skip a panel with a drone right over it: cheapest insertion would put it at
        # that drone's own position, a re-inspection without moving. Same rule as
        # failure_injector._resolve_scheduled_panel (PANEL_BUSY_DIST).
        visited = [p for p in visited
                   if not any((c[0] - p[0]) ** 2 + (c[1] - p[1]) ** 2 <= PANEL_BUSY_DIST ** 2
                              for c in cur.values())]
        if not visited:
            panel = [sx, sy]
        else:
            panel = min(visited, key=d2)
            if d2(panel) > 1e-6:
                print(f'[reinspect] scheduled panel ({sx:.1f}, {sy:.1f}) not inspected yet — using '
                      f'nearest inspected ({panel[0]:.1f}, {panel[1]:.1f})', flush=True)
        target = [float(panel[0]), float(panel[1]), sz]

        # Cheapest insertion over every drone still flying its route (a landing or
        # landed drone only if none is), from its current position.
        candidates = [n for n in active if n not in busy] or list(active)
        best = None
        for name in candidates:
            route = [cur[name]] + [wp[0] for wp in remaining_own[name]]
            for i in range(1, len(route) + 1):
                a = route[i - 1]
                cost = math.dist(a[:2], target[:2])
                if i < len(route):
                    b = route[i]
                    cost += math.dist(target[:2], b[:2]) - math.dist(a[:2], b[:2])
                if best is None or cost < best[0]:
                    best = (cost, name, i - 1)
        _, drone, pos = best
        own = remaining_own[drone]
        speed = (_nearest_speed(target, [wp[0] for wp in own], [wp[1] for wp in own])
                 if own else 2.0)
        combined = own[:pos] + [(target, speed)] + own[pos:]
        print(f'[reinspect] {drone} re-inspects ({target[0]:.1f}, {target[1]:.1f}) at route '
              f'position {pos} of {len(own)}', flush=True)
        msg = self._String()
        msg.data = json.dumps({'drone': drone, 'xyz': target,
                               'scheduled_xyz': [sx, sy, sz]})
        self._reinsp_pub.publish(msg)
        return drone, combined

    def _do_reinspect(self) -> None:
        """Handle one queued panel-anomaly trigger. Safe to call repeatedly —
        each call drains one entry from `_pending_reinspect`, so several panel
        anomalies scheduled at different delays each get their own re-visit
        instead of only the first one being handled."""
        with self._lock:
            if not self._pending_reinspect:
                self._reinspect_event.clear()
                return
            cfg = self._pending_reinspect.pop(0)
            if not self._pending_reinspect:
                self._reinspect_event.clear()

        lookback = int(cfg.get('lookback', 3))

        with self._lock:
            active = sorted(self._active)
            idle = {n for n in active if self._idle(n)}
            busy = idle | {n for n in active if self._taking_off(n)}
            history_snap = list(self._visited_history[-lookback:])
            remaining_own = {
                n: [(self._wp_pos[n][j], self._wp_spd[n][j])
                    for j in range(self._next_wp[n], len(self._wp_pos[n]))]
                for n in active
            }

        # Pause the drones still flying their route (see _idle for why not the others)
        for name in active:
            if name not in busy:
                self._publish(name, self._MissionUpdate.PAUSE)
        print(f'[reinspect] paused {sorted(set(active) - busy)}'
              + (f', idle (landing/landed) {sorted(idle)}' if idle else ''), flush=True)
        time.sleep(0.3)

        if cfg.get('xyz') is not None:
            reinspect_drone, combined_own = self._scheduled_reinspect(
                cfg, active, busy, idle, remaining_own)
        else:
            reinspect_drone, combined_own = self._lookback_reinspect(
                history_snap, active, remaining_own)

        # Build new plans: reinspection inserted for the reinspect drone; remaining-only for others
        new_plans = {}
        for name in active:
            if name == reinspect_drone:
                combined = combined_own
            else:
                combined = remaining_own[name]
            new_plans[name] = (combined, build_drone_plan(self._takeoff_height, combined))

        with self._lock:
            for name, (combined, _) in new_plans.items():
                self._wp_pos[name]  = [list(wp[0]) for wp in combined]
                self._wp_spd[name]  = [float(wp[1]) for wp in combined]
                self._next_wp[name] = 0
            self._total_wps = sum(len(self._wp_pos[n]) for n in self._active)
            if self._total_wps == 0:
                self._done_event.set()

        for name, (combined, steps) in new_plans.items():
            if name not in busy:
                self._publish(name, self._MissionUpdate.EXECUTE, steps)
            elif name not in idle or combined:
                self._send_when_settled(name, steps, idle=name in idle)

    def run(self) -> None:
        import rclpy

        # Wait for each drone's mission interpreter to subscribe
        timeout = 10.0
        for name, pub in self._pubs.items():
            deadline = time.time() + timeout
            while pub.get_subscription_count() == 0:
                if time.time() > deadline:
                    self._node.get_logger().warn(f'[{name}] no subscriber after {timeout}s')
                    break
                time.sleep(0.05)
            self._node.get_logger().info(f'[{name}] subscriber ready')

        # Send the initial coverage mission to every drone
        for name, plan in self._flight.items():
            steps = build_drone_plan(plan['takeoff_height'], plan['waypoints'])
            self._publish(name, self._MissionUpdate.EXECUTE, steps)
            self._node.get_logger().info(f'[{name}] sent {len(steps)} steps')
        self._mission_start_time = time.time()

        if not self._failure_cfg and not self._panel_failure_cfg:
            while not self._done_event.is_set():
                rclpy.spin_once(self._node, timeout_sec=0.1)
            return

        # Spin in background so pose callbacks fire; handle events in main thread
        def _spin():
            while not self._done_event.is_set():
                try:
                    rclpy.spin_once(self._node, timeout_sec=0.1)
                except Exception:
                    break

        spin_thread = threading.Thread(target=_spin, daemon=True)
        spin_thread.start()

        # Start one panel failure timer per time-based anomaly (legacy); progress-based
        # ones are fired from the pose callback.
        for cfg in self._panel_failure_cfg:
            if 'at_progress' in cfg:
                print(f'[reinspect] panel failure scheduled at progress '
                      f'{float(cfg["at_progress"]):.0%}', flush=True)
                continue
            delay = float(cfg.get('delay', 30.0))
            def _trigger_reinspect(cfg=cfg, delay=delay):
                time.sleep(delay)
                with self._lock:
                    self._pending_reinspect.append(cfg)
                self._reinspect_event.set()
            threading.Thread(target=_trigger_reinspect, daemon=True).start()
            print(f'[reinspect] panel failure scheduled in {delay:.1f}s', flush=True)

        while not self._done_event.is_set():
            if self._failure_event.is_set():
                self._do_replan()
            if self._reinspect_event.is_set():
                self._do_reinspect()
            time.sleep(0.05)

        spin_thread.join(timeout=5.0)

    def destroy(self) -> None:
        self._node.destroy_node()


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("mission")
    parser.add_argument("--use-sim-time", action="store_true")
    parser.add_argument("--verbose", action="store_true")
    parser.add_argument("--no-panels", action="store_true",
                        help="Skip publishing solar panel markers to the AR overlay")
    parser.add_argument("--use-powell", action="store_true",
                        help="Optimise BINPAT UAV weights with Powell's method to minimise makespan")
    parser.add_argument("--no-return-cost", action="store_true",
                        help="Leave the return flight to the start position out of the BINPAT "
                             "cost (drones land at their last waypoint)")
    parser.add_argument("--replan", choices=["full", "local", "none"], default="full",
                        help="Type I recovery: full repartition of all unvisited waypoints "
                             "(Luna et al. 2024), local split of the failed drone's waypoints, "
                             "or none (no reassignment)")
    parser.add_argument("--replan-phi", type=float, default=math.inf,
                        help="Eq. 11 threshold: execute the full repartition W_N only if "
                             "C(W_O)/C(W_N) <= phi (default inf: always)")
    args = parser.parse_args()

    with open(args.mission, "r", encoding="utf-8") as handle:
        payload = yaml.safe_load(handle)
    use_cartesian = bool(payload.get("use_cartesian_coordinates", False))
    takeoff_height = float(payload.get("takeoff_height", 2.0))
    max_wp_distance = payload.get("max_wp_distance")
    if max_wp_distance is not None:
        max_wp_distance = float(max_wp_distance)
    filter_collinear = bool(payload.get("filter_collinear", False))
    uav_names = [str(u) for u in payload["uavList"]]
    failure_cfg = payload.get('failure_injection') or {}
    panel_failure_cfg = payload.get('panel_failure_injection') or []
    if isinstance(panel_failure_cfg, dict):
        panel_failure_cfg = [panel_failure_cfg]

    import rclpy
    rclpy.init()

    initial_positions = read_initial_positions(uav_names, args.use_sim_time, args.verbose)
    if args.no_return_cost:
        from swarm_pylib.binpat import Binpat
        Binpat.INCLUDE_RETURN_COST = False
    _, mission = MissionInterpreter.planner(0, payload, use_cartesian, initial_positions, max_wp_distance, filter_collinear, use_powell=args.use_powell)
    flight = build_flight_plan(mission, takeoff_height)

    # 'at_waypoint': 'random' can only be resolved here, once each drone's real
    # waypoint count is known. Skip for entries that use at_progress instead.
    for name, cfg in failure_cfg.items():
        if 'at_progress' in cfg:
            print(f'[failure] {name}: will fire at fleet progress '
                  f'{float(cfg["at_progress"]):.0%}', flush=True)
        elif cfg.get('at_waypoint') == 'random':
            n_wps = len(flight[name]['waypoints'])
            cfg['at_waypoint'] = random.randint(1, max(1, n_wps // 2))
            print(f'[failure] {name}: randomly selected at_waypoint={cfg["at_waypoint"]} '
                  f'(of {n_wps})', flush=True)

    node = MissionExecutorNode(flight, failure_cfg, takeoff_height, args.use_sim_time,
                               panel_failure_cfg=panel_failure_cfg,
                               use_powell=args.use_powell,
                               replan=args.replan, replan_phi=args.replan_phi,
                               coverage_wps=collect_waypoints(mission))

    if not args.no_panels:
        # Orientation from the first Area layer — determines panel yaw in RViz.
        panel_orientation = 90.0
        for _layer in payload.get('layers', []):
            if _layer.get('name') == 'Area' and 'orientation' in _layer:
                panel_orientation = float(_layer['orientation'])
                break

        # Arena bounds from area polygon vertices across all layers.
        _xs = [v[0] for _l in payload.get('layers', []) if _l.get('name') == 'Area'
               for v in _l.get('values', [])]
        _ys = [v[1] for _l in payload.get('layers', []) if _l.get('name') == 'Area'
               for v in _l.get('values', [])]
        if _xs and _ys:
            _margin = 4.0
            arena_size_x = (max(_xs) - min(_xs)) + _margin
            arena_size_y = (max(_ys) - min(_ys)) + _margin
        else:
            arena_size_x = arena_size_y = 30.0
        publish_ground_marker(node._node, arena_size_x, arena_size_y)

        all_waypoints = []
        for _uav, legs in mission.items():
            for leg in legs:
                if leg['name'] == 'LandPoint':
                    continue
                points = leg['values']
                if leg['name'] == 'Area' and len(points) > 2:
                    points = points[1:-1]
                for point in points:
                    if float(point[2]) > GROUND_Z:
                        all_waypoints.append([float(point[0]), float(point[1]), float(point[2])])
        publish_panel_markers(node._node, all_waypoints, orientation=panel_orientation)

        drone_waypoints = {
            name: [wp[0] for wp in plan['waypoints']]
            for name, plan in flight.items()
        }
        node._wp_tracker = WaypointMarkerTracker(node._node, drone_waypoints)
    try:
        node.run()
    finally:
        node.destroy()
        rclpy.shutdown()

    print("Mission complete")
    return 0


if __name__ == "__main__":
    sys.exit(main())
