#!/usr/bin/env python3
"""Standalone ROS2 node that injects drone failures into a decentralized mission.

Launched as a subprocess by run_experiments.py with a JSON config file.
Subscribes to all drone kb/add_fact topics to track waypoint progress using
simulation time. Failures are injected sequentially: each one waits for
min_delay (sim time since first assignment fact), then polls until at_progress
is reached, publishes the failure fact, and waits for recovery before moving
to the next entry.

Recovery is detected when all surviving drones receive a MissionUpdate with
action=EXECUTE and mission_id greater than the value seen at injection time.

Config file format (written by run_experiments.py):
    {
        "failures": [{"drone": "drone2", "delay": 20.0, "at_progress": 0.35,
                       "max_delay": 300.0}, ...],
        "drones":   ["drone0", "drone1", "drone2", "drone3", "drone4"]
    }

All random fields (drone, delay, at_progress) are resolved by run_experiments.py
before writing the config file — this node receives concrete values only.
"""

import argparse
import json
import re
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from as2_msgs.msg import MissionUpdate

from utils.waypoint_progress import (WaypointProgressTracker, collect_waypoints,
                                     collect_waypoints_from_raw_spec, REACH_DIST)


_MIN_PROGRESS_GAP = 0.07
# metres: a panel this close (xy) to a drone is "under" it (VISIT_THRESHOLD of the metrics)
PANEL_BUSY_DIST = 0.4


class FailureInjectorNode(Node):

    def __init__(self, failures: list, drone_names: list,
                 mission_file: str | None = None,
                 reinspect: list | None = None,
                 world_file: str | None = None) -> None:
        super().__init__('failure_injector')

        self._failures   = sorted(failures, key=lambda f: float(f.get('at_progress', 0.3)))
        self._drones     = drone_names
        self._current    = 0           # index of the failure being processed

        # KB progress state — updated by add_fact subscriptions
        self._goto_to_wp:     dict = {}  # (drone_ns, goto_N) -> wp_N
        self._finished_gotos: set  = set()
        self._drone_finished: dict = {ns: set() for ns in drone_names}  # drone_ns -> {wp_N, ...}
        self._n_total:        int  = 0   # fleet total, from KB query on mission start
        self._drone_total:    dict = {}  # drone_ns -> assigned WP count, from KB query
        self._mission_start:  float = None  # time.monotonic() of first goto_to_wp fact

        self._pending_finished: list = []  # waypoint names finished since last log flush

        # Recovery state
        self._injected_drone:        str   = None
        self._pre_inject_mission_id: int   = -1
        self._mission_ids:           dict  = {}    # drone_ns -> latest mission_id
        self._last_injected_ratio:   float = None  # fleet ratio at last injection

        # Pose-based tracker — uses the shared WaypointProgressTracker so completion is
        # measured identically to send_mission.py
        self._pose_tracker: WaypointProgressTracker | None = None
        self._cur_xy: dict = {}  # drone_ns -> (x, y), latest pose
        if mission_file:
            try:
                import yaml
                spec = yaml.safe_load(Path(mission_file).read_text())
                if 'layers' in spec:
                    wps = collect_waypoints_from_raw_spec(spec)
                else:
                    wps = collect_waypoints(spec)
                self._pose_tracker = WaypointProgressTracker(wps)
                self.get_logger().info(
                    f'Pose tracker ready — {len(wps)} wps  reach={REACH_DIST}m')
            except Exception as exc:
                self.get_logger().warn(
                    f'Pose tracker disabled — could not load waypoints: {exc}')

        # wp_<i> -> [x, y, z] as send_mission.py names them. Needs the spawn
        # positions (world file) because the sweep order depends on them. Used to
        # resolve scheduled panel anomalies given by coordinates.
        self._wp_xyz: dict = {}
        if mission_file and world_file:
            try:
                import yaml
                from generate_failure_schedule import mission_waypoints, world_initial_positions
                spec = yaml.safe_load(Path(mission_file).read_text())
                wps = mission_waypoints(spec, world_initial_positions(Path(world_file)))
                self._wp_xyz = {f'wp_{i}': list(w) for i, w in enumerate(wps)}
            except Exception as exc:
                self.get_logger().warn(f'Waypoint id map disabled: {exc}')

        # Subscriptions
        from geometry_msgs.msg import PoseStamped
        from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
        pose_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        for ns in drone_names:
            self.create_subscription(
                String, f'/{ns}/kb/add_fact', self._make_add_fact_cb(ns), 10)
            self.create_subscription(
                MissionUpdate, f'/{ns}/mission_update',
                self._make_mission_update_cb(ns), 10)
            self.create_subscription(
                PoseStamped, f'/{ns}/self_localization/pose',
                self._make_pose_cb(ns), pose_qos)

        # One publisher per drone KB
        self._kb_pubs = {
            ns: self.create_publisher(String, f'/{ns}/kb/add_fact', 10)
            for ns in drone_names
        }

        # Panel anomaly injection (reinspect entries)
        self._reinspect = reinspect or []
        self._reinspect_done = [False] * len(self._reinspect)
        self._last_reinspect_ratio: float | None = None

        self._state = 'WAITING_START'
        self.create_timer(1.0, self._tick)
        self.create_timer(1.0, self._flush_progress_log)
        if self._reinspect:
            self.create_timer(1.0, self._panel_tick)
        drone_list = ', '.join(drone_names)
        self.get_logger().info(
            f'Failure injector ready — {len(failures)} failure(s), '
            f'{len(self._reinspect)} panel anomaly injection(s) planned  '
            f'|  drones: {drone_list}')
        for i, f in enumerate(failures):
            self.get_logger().info(
                f'  [{i}] {f["drone"]}  '
                f'min_delay={f.get("delay", 20.0):.0f}s  '
                f'at_progress={f.get("at_progress", 0.3):.0%}  '
                f'max_delay={f.get("max_delay", 300.0):.0f}s'
            )
        for i, r in enumerate(self._reinspect):
            self.get_logger().info(
                f'  [reinspect {i}] waypoint={r.get("waypoint", "random")}  '
                f'delay={r.get("delay", 30.0):.0f}s'
            )

    # ── subscription callbacks ────────────────────────────────────────────

    def _make_add_fact_cb(self, drone_ns: str):
        def _cb(msg: String) -> None:
            for line in msg.data.split('\n'):
                parts = line.split()
                if len(parts) < 3:
                    continue
                subj, pred, obj = parts[0], parts[1], parts[2].strip('"\'')
                if pred == 'to' and subj.startswith('goto_') and obj.startswith('wp_'):
                    self._goto_to_wp[(drone_ns, subj)] = obj
                    if self._mission_start is None:
                        self._mission_start = time.monotonic()
                        self.get_logger().info('Mission started (first goto→wp fact seen)')
                elif pred == 'status' and obj == 'finished' and subj.startswith('goto_'):
                    key = (drone_ns, subj)
                    if key not in self._finished_gotos:
                        self._finished_gotos.add(key)
                        wp = self._goto_to_wp.get(key, subj)
                        self._drone_finished[drone_ns].add(wp)
                        self._pending_finished.append((drone_ns, wp))
        return _cb

    def _make_mission_update_cb(self, ns: str):
        def _cb(msg: MissionUpdate) -> None:
            self._mission_ids[ns] = msg.mission_id
        return _cb

    def _make_pose_cb(self, ns: str):
        def _cb(msg) -> None:
            p = msg.pose.position
            self._cur_xy[ns] = (p.x, p.y)
            if self._pose_tracker is not None:
                self._pose_tracker.mark_near(p.x, p.y)
        return _cb

    # ── helpers ──────────────────────────────────────────────────────────

    def _query_n_total(self) -> int:
        """Query drone0's KB for all assignedTo facts.

        Blocks for ~2s (one ros2 service call). Called once on mission start.
        Populates self._drone_total (per-drone WP counts) as a side effect.
        Each drone's KB contains all WP assignments (not just its own).
        """
        try:
            result = subprocess.run(
                ['ros2', 'service', 'call', f'/{self._drones[0]}/kb/query',
                 'kb_msgs/srv/Query', "{patterns: ['?point assignedTo ?drone']}"],
                capture_output=True, text=True, timeout=15.0,
            )
        except subprocess.TimeoutExpired:
            return 0
        match = re.search(r"json='(.*?)'(?:,\s*error_msg)", result.stdout, re.DOTALL)
        if not match:
            return 0
        try:
            bindings = json.loads(match.group(1))
        except json.JSONDecodeError:
            return 0
        drone_wps: dict = {}
        for b in bindings:
            pt, dr = b.get('point', ''), b.get('drone', '')
            if pt.startswith('wp_') and dr:
                drone_wps.setdefault(dr, set()).add(pt)
        self._drone_total = {dr: len(wps) for dr, wps in drone_wps.items()}
        return sum(self._drone_total.values())

    def _progress(self):
        """Return (n_finished_wps, n_total_wps)."""
        finished = {self._goto_to_wp[k] for k in self._finished_gotos if k in self._goto_to_wp}
        return len(finished), self._n_total

    def _elapsed(self) -> float:
        """Wall-clock seconds since the first assignment fact arrived."""
        if self._mission_start is None:
            return 0.0
        return time.monotonic() - self._mission_start

    def _recovery_complete(self) -> bool:
        """True once all surviving drones have received EXECUTE with mission_id > pre-inject."""
        surviving = [ns for ns in self._drones if ns != self._injected_drone]
        return all(
            self._mission_ids.get(ns, -1) > self._pre_inject_mission_id
            for ns in surviving
        )

    # ── progress log (1 Hz wall-clock timer) ─────────────────────────────

    def _flush_progress_log(self) -> None:
        if not self._pending_finished:
            return
        batch = self._pending_finished[:]
        self._pending_finished.clear()

        fleet_fin = len({self._goto_to_wp[k] for k in self._finished_gotos
                         if k in self._goto_to_wp})
        n_tot = self._n_total

        new_wps = '  '.join(f'{ns}→{wp}' for ns, wp in batch)
        drone_cols = '   '.join(
            f'{ns}: {len(self._drone_finished[ns])}/{self._drone_total[ns]} '
            f'({len(self._drone_finished[ns]) / self._drone_total[ns]:.0%})'
            if self._drone_total.get(ns) else f'{ns}: ?'
            for ns in self._drones
        )
        fleet_str = (
            f'fleet: {fleet_fin}/{n_tot} ({fleet_fin / n_tot:.0%})' if n_tot
            else f'fleet: {fleet_fin}/?'
        )
        if self._pose_tracker is not None:
            p_fin, p_tot = self._pose_tracker.progress()
            pose_str = f'   pose: {p_fin}/{p_tot} ({p_fin / max(p_tot, 1):.0%})'
        else:
            pose_str = ''
        self.get_logger().info(
            f'wp+  {new_wps}\n'
            f'     {drone_cols}   |   {fleet_str}{pose_str}'
        )

    # ── state machine (1 Hz sim-time timer) ──────────────────────────────

    def _tick(self) -> None:

        if self._state == 'WAITING_START':
            if self._goto_to_wp:
                self.get_logger().info('Querying KB for total waypoint count (~2s)...')
                n_total = self._query_n_total()
                if n_total == 0:
                    self.get_logger().warn('KB query returned 0 — retrying next tick')
                    return
                self._n_total = n_total
                per_drone = '  '.join(
                    f'{d}: {self._drone_total.get(d, "?")}' for d in self._drones)
                self.get_logger().info(
                    f'Total waypoints: {n_total}  ({per_drone})')
                for i, f in enumerate(self._failures):
                    target = int(float(f.get('at_progress', 0.3)) * n_total)
                    self.get_logger().info(
                        f'  [{i}] {f["drone"]} — fires after '
                        f'~{target}/{n_total} wps ({f.get("at_progress", 0.3):.0%})'
                        f' + {f.get("delay", 20.0):.0f}s min delay')
                self._state = 'WAITING_DELAY' if self._failures else 'DONE'

        elif self._state == 'WAITING_DELAY':
            f = self._failures[self._current]
            min_delay = float(f.get('delay', 20.0))
            elapsed = self._elapsed()
            if elapsed >= min_delay:
                self.get_logger().info(
                    f'[{self._current}] min delay reached (t+{elapsed:.0f}s) '
                    f'— now polling for progress ≥ {f.get("at_progress", 0.3):.0%}')
                self._state = 'POLLING_PROGRESS'

        elif self._state == 'POLLING_PROGRESS':
            MIN_PROGRESS_GAP = _MIN_PROGRESS_GAP
            f = self._failures[self._current]
            at_progress = float(f.get('at_progress', 0.3))
            max_delay   = float(f.get('max_delay', 300.0))
            n_fin, n_tot = self._progress()
            ratio = n_fin / n_tot if n_tot > 0 else 0.0

            # max_delay is always a hard override — check before the gap guard so a
            # stalled mission (gap stays 0) cannot permanently block injection.
            if self._elapsed() >= max_delay:
                self.get_logger().warn(
                    f'[{self._current}] max_delay {max_delay:.0f}s reached — '
                    f'injecting regardless (progress {n_fin}/{n_tot})')
                self._state = 'INJECTING'
                return

            if self._last_injected_ratio is not None:
                gap = ratio - self._last_injected_ratio
                if gap < MIN_PROGRESS_GAP:
                    self.get_logger().info(
                        f'[{self._current}] waiting to inject {f["drone"]}  '
                        f'progress: {n_fin}/{n_tot} ({ratio:.0%})  need: {at_progress:.0%}  '
                        f'gap since last injection: {gap:.0%}/{MIN_PROGRESS_GAP:.0%}  '
                        f't+{self._elapsed():.0f}s',
                        throttle_duration_sec=5.0)
                    return

            self.get_logger().info(
                f'[{self._current}] waiting to inject {f["drone"]}  '
                f'progress: {n_fin}/{n_tot} ({ratio:.0%})  need: {at_progress:.0%}  '
                f't+{self._elapsed():.0f}s',
                throttle_duration_sec=5.0)
            if n_tot > 0 and ratio >= at_progress:
                self._state = 'INJECTING'

        elif self._state == 'INJECTING':
            f = self._failures[self._current]
            drone_ns = f['drone']
            n_fin, n_tot = self._progress()
            self._pre_inject_mission_id = max(self._mission_ids.values(), default=-1)
            self._injected_drone = drone_ns
            msg = String()
            msg.data = f'{drone_ns} droneStatus failed'
            # Broadcast to ALL drones' KBs, not just the failing one.
            # Each drone's _do_failure_recovery queries its own KB for already-failed
            # drones to exclude from re-auction bidders.  If the fact is only in the
            # failing drone's KB, a second failure on a different drone will not see it
            # and will include the already-landed drone as a valid bidder.
            for pub in self._kb_pubs.values():
                pub.publish(msg)
            self._last_injected_ratio = n_fin / max(n_tot, 1)
            sep = '=' * 52
            self.get_logger().warn(
                f'\n{sep}\n'
                f'  FAILURE INJECTED [{self._current}]  drone={drone_ns}\n'
                f'  progress: {n_fin}/{n_tot} ({n_fin / max(n_tot, 1):.0%})  '
                f'threshold: {f.get("at_progress", 0.3):.0%}  '
                f't+{self._elapsed():.0f}s\n'
                f'{sep}')
            self._state = 'WAITING_RECOVERY'

        elif self._state == 'WAITING_RECOVERY':
            if self._recovery_complete():
                ids = '  '.join(f'{ns}:{mid}' for ns, mid in self._mission_ids.items())
                self.get_logger().info(
                    f'[{self._current}] recovery complete  |  mission_ids: {ids}')
                self._current += 1
                self._injected_drone = None
                if self._current >= len(self._failures):
                    self.get_logger().info('All failures injected and recovered — shutting down')
                    self._state = 'DONE'
                else:
                    self._state = 'WAITING_DELAY'

    # ── panel anomaly injection (1 Hz timer) ─────────────────────────────

    def _panel_tick(self) -> None:
        if self._mission_start is None:
            return
        import random as _random
        elapsed = self._elapsed()
        n_fin, n_tot = self._progress()
        ratio = n_fin / n_tot if n_tot > 0 else 0.0
        for i, entry in enumerate(self._reinspect):
            if self._reinspect_done[i]:
                continue
            if elapsed < float(entry.get('delay', 0.0)):
                continue
            if n_tot == 0 or ratio < float(entry.get('at_progress', 0.0)):
                continue
            if (self._last_reinspect_ratio is not None and
                    ratio - self._last_reinspect_ratio < _MIN_PROGRESS_GAP):
                continue
            wp = entry.get('waypoint', 'random')
            if entry.get('xyz') is not None and self._wp_xyz:
                wp = self._resolve_scheduled_panel(i, entry)
                if wp is None:
                    continue
            elif wp == 'random':
                all_finished: set = set()
                for fs in self._drone_finished.values():
                    all_finished |= fs
                if not all_finished:
                    self.get_logger().warn(
                        f'[reinspect {i}] no finished waypoints yet — retrying next tick')
                    continue
                wp = _random.choice(sorted(all_finished))
            msg = String()
            msg.data = f'{wp} panelStatus anomaly'
            for pub in self._kb_pubs.values():
                pub.publish(msg)
            self._reinspect_done[i] = True
            self._last_reinspect_ratio = ratio
            sep = '=' * 52
            self.get_logger().warn(
                f'\n{sep}\n'
                f'  PANEL ANOMALY INJECTED [{i}]  waypoint={wp}\n'
                f'  t+{elapsed:.0f}s\n'
                f'{sep}')

    def _resolve_scheduled_panel(self, i: int, entry: dict) -> str | None:
        """Scheduled panel if already inspected, else the inspected panel nearest to it.

        The schedule picks the panel before the run, but whether it has been
        inspected at `at_progress` depends on each method's visit order. A
        re-inspection only makes sense for an inspected panel, so fall back to
        the closest one and log the substitution.
        """
        def _d2(wp_id):
            p = self._wp_xyz.get(wp_id)
            return float('inf') if p is None else sum((a - b) ** 2 for a, b in zip(p, entry['xyz']))

        # A panel with a drone right over it when the anomaly fires would be
        # "re-inspected" without moving (the hybrid inserts it at that drone's own
        # position): skip it and take the next inspected panel. Same rule in
        # mission_executor._scheduled_reinspect.
        def _under_drone(wp_id):
            p = self._wp_xyz.get(wp_id)
            return p is not None and any(
                (x - p[0]) ** 2 + (y - p[1]) ** 2 <= PANEL_BUSY_DIST ** 2
                for x, y in self._cur_xy.values())

        target = min(self._wp_xyz, key=_d2)
        finished: set = set()
        for fs in self._drone_finished.values():
            finished |= fs
        finished = {wp for wp in finished if not _under_drone(wp)}
        if target in finished:
            entry['panel_used'] = target
            return target
        if not finished:
            self.get_logger().warn(f'[reinspect {i}] no finished waypoints yet — retrying next tick')
            return None
        used = min(finished, key=_d2)
        self.get_logger().warn(
            f'[reinspect {i}] scheduled {target} not inspected yet or under a drone — using nearest '
            f'inspected {used} ({_d2(used) ** 0.5:.1f} m away)')
        entry['panel_used'] = used
        return used

    def done(self) -> bool:
        return self._state == 'DONE' and all(self._reinspect_done)


def main() -> None:
    parser = argparse.ArgumentParser(description='Decentralized failure injector node')
    parser.add_argument('config', help='JSON config file produced by run_experiments.py')
    args = parser.parse_args()

    with open(args.config) as fh:
        cfg = json.load(fh)

    rclpy.init()
    node = FailureInjectorNode(cfg['failures'], cfg['drones'],
                               mission_file=cfg.get('mission_file'),
                               reinspect=cfg.get('reinspect'),
                               world_file=cfg.get('world_file'))
    try:
        while rclpy.ok() and not node.done():
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
