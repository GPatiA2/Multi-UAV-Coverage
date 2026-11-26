#!/usr/bin/env python3
"""
metric_scripts/computational_efficiency.py

Computational efficiency comparison between centralized and decentralized
coordination architectures, as a function of fleet size and problem complexity.

Two symmetric offline benchmarks:

  1. Centralized path-planning (BackAndForce):
       Calls BackAndForce.generate_path() directly — no ROS needed.
       Measures the path geometry computation that the ground station runs
       before any drone moves, and repeats on every replanning event.

  2. Decentralized auction (live ROS2 nodes):
       Launches as2_auction_behavior_node instances (one per drone namespace)
       and times the action round-trip from goal submission to result received.
       Uses the greedy_sequential plugin, matching real experiment configuration.
       Measures the full distributed protocol: computation + DDS communication.

Usage
-----
    python3 metric_scripts/computational_efficiency.py
    python3 metric_scripts/computational_efficiency.py --no-plot
    python3 metric_scripts/computational_efficiency.py --save-csv out.csv
    python3 metric_scripts/computational_efficiency.py --save-fig fig.png
    python3 metric_scripts/computational_efficiency.py --modes centralized

Prerequisites
-------------
ROS2 DDS peer discovery requires multicast on the loopback interface.
Run once per boot (needs sudo) before executing this script:

    sudo ip link set lo multicast on
"""

__authors__ = 'Guillermo GP-Lenza'
__license__ = 'BSD-3-Clause'

import argparse
import atexit
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Dict, List, Optional

import numpy as np

# ---------------------------------------------------------------------------
# Global child-process registry — populated by _launch_drone_nodes,
# cleaned up by _cleanup_all_procs on exit or SIGINT/SIGTERM.
# ---------------------------------------------------------------------------

_all_procs: List[subprocess.Popen] = []


def _cleanup_all_procs() -> None:
    """Kill every tracked child process and its entire process group."""
    for p in _all_procs:
        try:
            # os.killpg targets the whole process tree (ros2 launch spawns
            # children of its own that would otherwise become zombies).
            os.killpg(os.getpgid(p.pid), signal.SIGTERM)
        except (ProcessLookupError, OSError):
            pass
    for p in _all_procs:
        try:
            p.wait(timeout=4.0)
        except (subprocess.TimeoutExpired, ChildProcessError):
            try:
                os.killpg(os.getpgid(p.pid), signal.SIGKILL)
            except (ProcessLookupError, OSError):
                pass
    _all_procs.clear()


def _signal_handler(signum, frame) -> None:
    print('\n[cleanup] Signal received — terminating all child processes...',
          file=sys.stderr)
    _cleanup_all_procs()
    sys.exit(130)  # 128 + SIGINT


# Register cleanup on normal exit and on SIGINT / SIGTERM
atexit.register(_cleanup_all_procs)
signal.signal(signal.SIGINT,  _signal_handler)
signal.signal(signal.SIGTERM, _signal_handler)

SCRIPT_DIR  = Path(__file__).parent
PROJECT_DIR = SCRIPT_DIR.parent

sys.path.insert(0, str(PROJECT_DIR))
from swarm_pylib.back_and_force import BackAndForce
from swarm_pylib.binpat import Binpat
from generate_mission import generate_strip_areas, waypoints_for_areas


# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------

STREET_SPACING  = 1.0   # metres between coverage streets  (matches experiments)
WP_SPACE        = 1.0   # metres between waypoints          (matches experiments)
COVERAGE_HEIGHT = 5.0   # flight height (m)
ARENA_HALF      = 5.0   # arena spans [-ARENA_HALF, ARENA_HALF]

N_PLANNER_REPS = 20     # timing repetitions for the BackAndForce benchmark
N_AUCTION_REPS = 5      # timing repetitions per (n_drones, n_items) config

FLEET_SIZES = [2, 3, 4, 5]   # drone counts to benchmark
AREA_COUNTS = [1, 2, 3, 5]   # area / item counts to benchmark
ARENA_SIZES = [5.0, 10.0, 15.0, 20.0]  # arena_half values (m) → 10×10, 20×20, 30×30, 40×40 m²

# plugin_name selects the bidding/coordination algorithm loaded into the node
AUCTION_PLUGIN      = 'greedy_sequential'
CBBA_PLUGIN         = 'cbba'
# goal.type selects the item-scoring plugin used inside the auction algorithm
AUCTION_ITEM_TYPE   = 'coordinate_item'
NODE_STARTUP_WAIT = 5.0   # seconds to wait for auction nodes before sending goal
ACTION_TIMEOUT    = 30.0  # seconds to wait for an auction result

# Per-plugin behavior config files (plugin_name in config.yaml must match)
_PLUGIN_CONFIG = {
    'greedy_sequential': str(PROJECT_DIR / 'config' / 'config.yaml'),
    CBBA_PLUGIN:         str(PROJECT_DIR / 'config' / 'config_cbba.yaml'),
}

_DEBUG_NODES = False       # set via --debug-nodes; shows node stdout/stderr

# Action server is at /{namespace}/AuctionBehavior  (verbatim case)
AUCTION_ACTION_NAME = 'AuctionBehavior'


# ---------------------------------------------------------------------------
# Section 1: Centralized path-planner benchmark (offline, no ROS)
# ---------------------------------------------------------------------------

def benchmark_planner(n_areas: int,
                      n_drones: int = 2,
                      use_powell: bool = False,
                      arena_half: float = ARENA_HALF,
                      street_spacing: float = STREET_SPACING,
                      wp_space: float = WP_SPACE,
                      n_reps: int = N_PLANNER_REPS) -> Dict:
    """
    Time the full centralized planning pipeline for *n_areas* areas and
    *n_drones* drones: BackAndForce path generation + Binpat.distribute_area().

    This matches Luna et al.'s "CPU time" benchmark — both steps run on the
    ground station before any drone moves.  Binpat allocation scales with
    fleet size (larger assignment matrix), which is why more drones → more
    time, mirroring the fan in Luna et al. Figure 10.
    """
    areas = generate_strip_areas(
        count=n_areas, axis='y', prefix='area',
        x_min=-arena_half, x_max=arena_half,
        y_min=-arena_half, y_max=arena_half,
    )

    # Spread drones evenly along the arena bottom edge (same as fake pose publishers)
    initial_positions = [
        [-arena_half + (2.0 * arena_half * i / max(n_drones - 1, 1)),
         -arena_half, COVERAGE_HEIGHT]
        for i in range(n_drones)
    ]
    last_positions = initial_positions  # symmetric start/end

    # Equal weights — each drone covers the same path fraction (Luna et al. assumption)
    weights = [1.0 / n_drones] * n_drones

    # warm-up
    wps = waypoints_for_areas(areas, COVERAGE_HEIGHT, street_spacing, wp_space)
    Binpat.distribute_area(initial_positions, last_positions, wps, weights,
                           use_powell=use_powell)

    elapsed_ms = []
    for _ in range(n_reps):
        t0 = time.perf_counter()
        wps = waypoints_for_areas(areas, COVERAGE_HEIGHT, street_spacing, wp_space)
        Binpat.distribute_area(initial_positions, last_positions, wps, weights,
                               use_powell=use_powell)
        elapsed_ms.append((time.perf_counter() - t0) * 1e3)

    return {
        'n_areas':     n_areas,
        'n_drones':    n_drones,
        'arena_half':  arena_half,
        'plugin':      'powell_binpat' if use_powell else 'binpat',
        'n_waypoints': len(wps),
        'n':           n_reps,
        'mean_ms':     float(np.mean(elapsed_ms)),
        'std_ms':      float(np.std(elapsed_ms)),
        'min_ms':      float(np.min(elapsed_ms)),
        'max_ms':      float(np.max(elapsed_ms)),
    }


def run_planner_benchmark(area_counts: List[int] = AREA_COUNTS,
                          fleet_sizes: List[int] = FLEET_SIZES,
                          arena_sizes: List[float] = ARENA_SIZES,
                          n_reps: int = N_PLANNER_REPS,
                          use_powell: bool = False) -> List[Dict]:
    powell_tag = ' + Powell' if use_powell else ''
    print(f'[bench] Timing centralized path planner (BackAndForce{powell_tag}, no ROS)...')
    results = []
    for n_drones in fleet_sizes:
        for arena_half in arena_sizes:
            for n in area_counts:
                r = benchmark_planner(n, n_drones=n_drones, use_powell=use_powell,
                                      arena_half=arena_half, n_reps=n_reps)
                arena_m = arena_half * 2
                print(f'  drones={n_drones}  arena={arena_m:.0f}x{arena_m:.0f}m  '
                      f'areas={n:2d}  waypoints={r["n_waypoints"]:4d}  '
                      f'{r["mean_ms"]:.3f} ± {r["std_ms"]:.3f} ms')
                results.append(r)
    return results


# ---------------------------------------------------------------------------
# Section 2: Decentralized auction benchmark (live ROS2 nodes)
# ---------------------------------------------------------------------------

def _check_loopback_multicast() -> None:
    """
    Verify that multicast is enabled on the loopback interface.
    ROS2 DDS peer discovery uses multicast; without it nodes on the same
    machine cannot find each other and goals are silently rejected.

    Fix (run once per boot):  sudo ip link set lo multicast on
    """
    result = subprocess.run(
        ['ip', 'link', 'show', 'lo'],
        capture_output=True, text=True,
    )
    if 'MULTICAST' not in result.stdout:
        print(
            '[ERROR] Multicast is not enabled on the loopback interface.\n'
            '        ROS2 nodes will not discover each other and auction goals\n'
            '        will be silently rejected.\n'
            '        Fix (run once per boot):\n'
            '            sudo ip link set lo multicast on',
            file=sys.stderr,
        )
        sys.exit(1)


def _launch_drone_nodes(namespaces: List[str],
                        plugin: str = AUCTION_PLUGIN,
                        config_file: Optional[str] = None,
                        debug: bool = False) -> List[subprocess.Popen]:
    """
    Spawn per-drone node pair for each namespace:
      - as2_ca ca_gateway_node         (collective awareness / peer discovery)
      - as2_auction_behavior_node       (auction computation + KB fact publishing)

    knowledge_core is NOT needed: we subscribe to /{ns}/kb/add_fact directly
    as a plain std_msgs/String topic to observe auction results.

    config_file selects the behavior parameter YAML.  Defaults to the entry in
    _PLUGIN_CONFIG for the given plugin, falling back to config/config.yaml so
    that the auction behavior gets state_component: [self_localization/pose].
    Pass config_cbba.yaml when plugin='cbba' — that file sets plugin_name: cbba.

    debug=True keeps node stdout/stderr visible for troubleshooting.
    """
    sink = None if debug else subprocess.DEVNULL
    if config_file is None:
        config_file = _PLUGIN_CONFIG.get(plugin,
                                         str(PROJECT_DIR / 'config' / 'config.yaml'))
    procs = []
    for ns in namespaces:
        # Collective awareness gateway
        p_ca = subprocess.Popen(
            ['ros2', 'launch', 'as2_ca', 'ca_gateway_launch.py',
             f'namespace:={ns}'],
            stdout=sink, stderr=sink,
            start_new_session=True,   # own process group → killpg cleans subtree
        )
        # Auction behavior — launched via the package launch file so that
        # LaunchConfigurationFromConfigFile loads config.yaml, which sets
        # state_component: [self_localization/pose].  Bare ros2 run skips
        # this and leaves State components: [] → coordinate_item can't read pose.
        p_ab = subprocess.Popen(
            ['ros2', 'launch', 'as2_auction_behavior', 'auction_behavior_launch.py',
             f'namespace:={ns}',
             f'plugin_name:={plugin}',
             f'behavior_config_file:={config_file}'],
            stdout=sink, stderr=sink,
            start_new_session=True,
        )
        procs.extend([p_ca, p_ab])
        _all_procs.extend([p_ca, p_ab])   # register globally for Ctrl+C cleanup
    return procs


def _terminate_procs(procs: List[subprocess.Popen]) -> None:
    for p in procs:
        try:
            os.killpg(os.getpgid(p.pid), signal.SIGTERM)
        except (ProcessLookupError, OSError):
            pass
    for p in procs:
        try:
            p.wait(timeout=4.0)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(os.getpgid(p.pid), signal.SIGKILL)
            except (ProcessLookupError, OSError):
                pass
            p.wait()
    # Deregister from global list — already dead, atexit need not touch them
    for p in procs:
        try:
            _all_procs.remove(p)
        except ValueError:
            pass
    # Extra settle time: DDS peer tables take a moment to reflect that
    # nodes are gone. Without this, the next configuration's nodes see
    # ghost peers and the new action server conflicts with the old one.
    time.sleep(2.0)


def _add_fake_pose_publishers(node, namespaces: List[str]) -> None:
    """
    Publish static PoseStamped to /{ns}/self_localization/pose for every drone.

    The coordinate_item plugin reads drone pose through the Aerostack2 state
    interface, which subscribes to this topic.  Without an incoming pose message
    the state interface key is unregistered and the plugin falls back to a
    zero-distance score, making all bids identical.

    We spread the fake positions evenly across the arena bottom edge so each
    drone has a distinct distance profile to the waypoints, exercising the full
    greedy selection logic just as in a real mission.
    """
    from geometry_msgs.msg import PoseStamped

    n = len(namespaces)
    for i, ns in enumerate(namespaces):
        # spread drones evenly across x in [-ARENA_HALF, +ARENA_HALF]
        x = -ARENA_HALF + (2.0 * ARENA_HALF * i / max(n - 1, 1))
        msg = PoseStamped()
        msg.header.frame_id = 'earth'
        msg.pose.position.x = x
        msg.pose.position.y = -ARENA_HALF          # start of coverage strip
        msg.pose.position.z = COVERAGE_HEIGHT
        msg.pose.orientation.w = 1.0               # identity quaternion

        pub = node.create_publisher(PoseStamped, f'/{ns}/self_localization/pose', 10)
        # 10 Hz timer so the state interface receives data promptly on subscribe
        node.create_timer(0.1, lambda m=msg, p=pub: p.publish(m))


def _build_auction_goal(namespaces: List[str],
                        waypoints: List[tuple]):
    """
    Construct an Auction goal where each element is one coverage waypoint.

    Mirrors send_mission.py:build_auction_mission exactly:
      - feature_names = ['x', 'y', 'z']
      - each element = one (x, y, z) waypoint from the BackAndForce planner
      - goal.type = 'coordinate_item'   (same as auction_type in the real mission)

    The auction allocates individual waypoints to drones, not areas — areas are
    the centralized planner's input; waypoints are its output and the
    decentralized auction's input.
    """
    from as2_msgs.action import Auction
    from as2_msgs.msg import AuctionItem

    goal = Auction.Goal()
    goal.name     = 'efficiency_benchmark'
    goal.type     = AUCTION_ITEM_TYPE   # item-scoring plugin (coordinate_item)
    goal.bidders  = list(namespaces)
    goal.elements = [
        AuctionItem(
            name=f'wp_{i}',
            feature_names=['x', 'y', 'z'],
            features=[float(wp[0]), float(wp[1]), float(wp[2])],
        )
        for i, wp in enumerate(waypoints)
    ]
    return goal


class _KBConvergenceMonitor:
    """
    Measures auction convergence time by watching the auctioneer's KB topic —
    identical to how evaluate_metrics.auction_convergence() works on rosbags.

    The rosbag from a real decentralized run shows:
      - /{auctioneer}/kb/add_fact receives 'auctionStatus started'  (goal accepted)
      - /{auctioneer}/kb/add_fact receives 'auctionStatus completed' ~200ms later
      - drone0/auction_item_array_in: Count=0  (no StartAuction echoed back)

    We measure wall-clock time from goal submission to the first
    'auctionStatus completed' on the auctioneer's KB topic.
    """

    def __init__(self, auctioneer_ns: str):
        self._auctioneer = auctioneer_ns
        self.t_completed: Optional[float] = None
        self._done       = threading.Event()
        self._armed      = False   # ignore completions before the goal is sent

    def arm(self) -> None:
        """Call just before send_goal_async so stale KB messages are ignored."""
        self._armed = True

    def on_kb_fact(self, msg) -> None:
        if not self._armed or self._done.is_set():
            return
        if 'auctionstatus completed' in msg.data.lower():
            self.t_completed = time.perf_counter()
            self._done.set()

    def wait(self, timeout: float) -> bool:
        return self._done.wait(timeout=timeout)


def _run_single_auction_rep(namespaces: List[str],
                            waypoints: List[tuple],
                            plugin: str, startup_wait: float,
                            debug: bool,
                            config_file: Optional[str] = None) -> Optional[float]:
    """
    Launch fresh per-drone node pairs, send one auction goal to the auctioneer,
    and return elapsed ms from goal submission to 'auctionStatus completed' on
    the auctioneer's KB topic.

    This mirrors exactly how the real decentralized stack works:
      send_mission.py  →  DroneInterface.auction()  →  AuctionBehavior action
    and how evaluate_metrics.auction_convergence() measures it from rosbags.

    Nodes are freshly spawned each rep so DDS receive buffers are empty.
    """
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.executors import SingleThreadedExecutor
    from std_msgs.msg import String

    auctioneer = namespaces[0]

    procs = _launch_drone_nodes(namespaces, plugin, config_file=config_file, debug=debug)
    time.sleep(startup_wait)

    node    = rclpy.create_node('auction_benchmarker')
    monitor = _KBConvergenceMonitor(auctioneer)
    client  = ActionClient(
        node,
        __import__('as2_msgs.action', fromlist=['Auction']).Auction,
        f'/{auctioneer}/{AUCTION_ACTION_NAME}',
    )

    # Subscribe to auctioneer's KB add_fact topic — same signal used by
    # evaluate_metrics.auction_convergence() to measure real experiment timing.
    node.create_subscription(
        String,
        f'/{auctioneer}/kb/add_fact',
        monitor.on_kb_fact,
        10,
    )

    _add_fake_pose_publishers(node, namespaces)

    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()

    elapsed: Optional[float] = None
    try:
        if not client.wait_for_server(timeout_sec=10.0):
            print(f'    [WARN] action server not available', file=sys.stderr)
        else:
            time.sleep(2.0)   # let CA peer table and pose state settle
            goal    = _build_auction_goal(namespaces, waypoints)
            monitor.arm()
            t_send  = time.perf_counter()
            client.send_goal_async(goal)   # fire-and-forget; KB topic is the signal

            if monitor.wait(timeout=ACTION_TIMEOUT):
                elapsed = (monitor.t_completed - t_send) * 1e3
            else:
                print('    [WARN] convergence timed out', file=sys.stderr)
    finally:
        executor.shutdown(timeout_sec=2.0)
        node.destroy_node()
        _terminate_procs(procs)

    return elapsed


def benchmark_auction(n_drones: int, n_areas: int,
                      plugin: str = AUCTION_PLUGIN,
                      n_reps: int = N_AUCTION_REPS,
                      startup_wait: float = NODE_STARTUP_WAIT,
                      arena_half: float = ARENA_HALF,
                      config_file: Optional[str] = None) -> Dict:
    """
    Run *n_reps* independent single-auction rounds and return timing statistics.

    Waypoints are generated by running BackAndForce on *n_areas* synthetic
    strip areas — identical to what the centralized benchmark times — so each
    (n_drones, n_areas, arena_half) cell in the decentralized table is directly
    comparable to the corresponding centralized planning-time cell.

    Each rep restarts all drone nodes from scratch to eliminate stale DDS
    message contamination across reps.

    rclpy must already be initialized by the caller.
    """
    namespaces = [f'drone{i}' for i in range(n_drones)]

    # Generate the same waypoints the centralized planner would produce for
    # this area configuration — these become the auction's item list.
    areas     = generate_strip_areas(
        count=n_areas, axis='y', prefix='area',
        x_min=-arena_half, x_max=arena_half,
        y_min=-arena_half, y_max=arena_half,
    )
    waypoints = waypoints_for_areas(areas, COVERAGE_HEIGHT, STREET_SPACING, WP_SPACE)
    n_wps     = len(waypoints)

    elapsed_ms = []
    for rep in range(n_reps):
        print(f'  rep {rep+1}/{n_reps} (fresh nodes, {n_wps} waypoints)...')
        elapsed = _run_single_auction_rep(
            namespaces, waypoints, plugin, startup_wait, _DEBUG_NODES,
            config_file=config_file,
        )
        if elapsed is not None:
            elapsed_ms.append(elapsed)
            print(f'  rep {rep+1}/{n_reps}: {elapsed:.1f} ms')
        else:
            print(f'  rep {rep+1}/{n_reps}: FAILED (no result)')

    result_type = 'cbba' if plugin == CBBA_PLUGIN else 'decentralized_auction'

    if not elapsed_ms:
        return {'type': result_type, 'n_drones': n_drones, 'n_areas': n_areas,
                'arena_half': arena_half, 'plugin': plugin, 'n_waypoints': n_wps,
                'median_ms': float('nan'), 'mean_ms': float('nan'),
                'std_ms': float('nan'), 'n': 0}

    return {
        'type':        result_type,
        'n_drones':    n_drones,
        'n_areas':     n_areas,
        'arena_half':  arena_half,
        'plugin':      plugin,
        'n_waypoints': n_wps,
        'median_ms':   float(np.median(elapsed_ms)),
        'mean_ms':     float(np.mean(elapsed_ms)),
        'std_ms':      float(np.std(elapsed_ms)),
        'min_ms':      float(np.min(elapsed_ms)),
        'max_ms':      float(np.max(elapsed_ms)),
        'n':           len(elapsed_ms),
    }


def run_auction_benchmark(fleet_sizes: List[int] = FLEET_SIZES,
                          area_counts: List[int] = AREA_COUNTS,
                          arena_sizes: List[float] = ARENA_SIZES,
                          plugin: str = AUCTION_PLUGIN,
                          config_file: Optional[str] = None) -> List[Dict]:
    """Run the auction benchmark across all (n_drones, n_areas, arena_half) combinations."""
    _check_loopback_multicast()

    import rclpy
    rclpy.init()

    results = []
    try:
        for n_drones in fleet_sizes:
            for arena_half in arena_sizes:
                for n_areas in area_counts:
                    arena_m = arena_half * 2
                    print(f'\n[auction] drones={n_drones}, '
                          f'arena={arena_m:.0f}x{arena_m:.0f}m, areas={n_areas} '
                          f'(plugin: {plugin})')
                    r = benchmark_auction(n_drones, n_areas, plugin,
                                          arena_half=arena_half,
                                          config_file=config_file)
                    if not np.isnan(r['mean_ms']):
                        print(f'  → {r["mean_ms"]:.1f} ± {r["std_ms"]:.1f} ms  '
                              f'({r["n_waypoints"]} waypoints, n={r["n"]})')
                    results.append(r)
                    time.sleep(1.0)  # cooldown between configurations
    finally:
        rclpy.shutdown()

    return results


# ---------------------------------------------------------------------------
# Section 3: Print comparison table
# ---------------------------------------------------------------------------

def print_table(planner_results: List[Dict], auction_results: List[Dict]) -> None:
    print()
    print('=' * 82)
    print('CENTRALIZED — BackAndForce path planning time')
    print('=' * 82)
    print(f'{"Drones":>6}  {"Arena (m)":>9}  {"Areas":>6}  {"Waypoints":>10}  {"Mean (ms)":>10}  {"Std (ms)":>9}')
    print('-' * 58)
    for r in planner_results:
        arena_m = r.get('arena_half', ARENA_HALF) * 2
        print(f'{r.get("n_drones", "?"):>6}  {arena_m:>7.0f}x{arena_m:<4.0f}  '
              f'{r["n_areas"]:>6}  {r["n_waypoints"]:>10}  '
              f'{r["mean_ms"]:>10.3f}  {r["std_ms"]:>9.3f}')

    print()
    print('=' * 82)
    print('DECENTRALIZED — Auction action round-trip time (greedy_sequential)')
    print('=' * 82)
    print(f'{"Drones":>6}  {"Arena (m)":>9}  {"Areas":>6}  {"Waypoints":>10}  '
          f'{"Median (ms)":>11}  {"Mean (ms)":>10}  {"Std (ms)":>9}  {"N":>4}')
    print('-' * 78)
    for r in auction_results:
        arena_m = r.get('arena_half', ARENA_HALF) * 2
        print(f'{r["n_drones"]:>6}  {arena_m:>7.0f}x{arena_m:<4.0f}  '
              f'{r["n_areas"]:>6}  {r["n_waypoints"]:>10}  '
              f'{r["median_ms"]:>11.1f}  {r["mean_ms"]:>10.1f}  {r["std_ms"]:>9.1f}  {r["n"]:>4}')


# ---------------------------------------------------------------------------
# Section 4: Figure
# ---------------------------------------------------------------------------

def plot_comparison(planner_results: List[Dict],
                    auction_results: List[Dict],
                    save_path: Optional[Path] = None) -> None:
    try:
        import matplotlib.pyplot as plt
        import matplotlib.ticker as ticker
        from collections import defaultdict
    except ImportError:
        print('[plot] matplotlib not available — skipping figure')
        return

    FLEET_COLORS = {2: 'tab:blue', 3: 'tab:orange', 4: 'tab:green', 5: 'tab:red'}
    CENT_COLOR   = 'slategray'

    # --- Group decentralized results by fleet size, x = n_waypoints ----------
    # n_waypoints is used as the x-axis because it collapses both n_areas and
    # arena_half into one "total problem complexity" number that scales O(area²).
    by_fleet: Dict = defaultdict(list)
    for r in auction_results:
        if not np.isnan(r.get('mean_ms', float('nan'))):
            by_fleet[r['n_drones']].append(
                (r['n_waypoints'], r['mean_ms'], r['std_ms'])
            )

    fig, ax_dec = plt.subplots(figsize=(10, 5))

    # --- Main: decentralized scatter + dashed fit (left y-axis) -------------
    for n_drones, points in sorted(by_fleet.items()):
        points.sort()
        xs    = [p[0] for p in points]
        ys    = [p[1] for p in points]
        yerrs = [p[2] for p in points]
        color = FLEET_COLORS.get(n_drones, 'gray')
        ax_dec.errorbar(xs, ys, yerr=yerrs, fmt='o', color=color,
                        capsize=3, markersize=5, linewidth=0,
                        label=f'{n_drones} drones')
        ax_dec.plot(xs, ys, '--', color=color, linewidth=1.2, alpha=0.7)

    ax_dec.set_xlabel('Total waypoints (problem complexity)', fontsize=11)
    ax_dec.set_ylabel('Mean auction time (ms)', fontsize=11)
    all_dec_ys_flat = [p[1] for pts in by_fleet.values() for p in pts]
    if all_dec_ys_flat:
        ax_dec.set_ylim(0, max(all_dec_ys_flat) * 1.25)
    ax_dec.grid(True, linestyle='--', alpha=0.4)
    ax_dec.legend(title='Fleet size', fontsize=9, title_fontsize=9,
                  loc='upper left')

    # --- Centralized: secondary y-axis (right), one line per fleet size ------
    if planner_results:
        ax_cent = ax_dec.twinx()
        by_fleet_cent: Dict = defaultdict(list)
        for r in planner_results:
            key = r.get('n_drones')   # None for old single-fleet CSVs
            by_fleet_cent[key].append((r['n_waypoints'], r['mean_ms'], r['std_ms']))

        all_cent_ys = [r['mean_ms'] for r in planner_results]
        cent_handles = []
        for n_drones, points in sorted(by_fleet_cent.items()):
            points.sort()
            cx    = [p[0] for p in points]
            cy    = [p[1] for p in points]
            ce    = [p[2] for p in points]
            color = FLEET_COLORS.get(n_drones, CENT_COLOR)
            label = ('Centralized planner (BackAndForce)'
                     if n_drones is None else f'{n_drones} drones')
            h = ax_cent.errorbar(cx, cy, yerr=ce, fmt='s--', color=color,
                                 capsize=3, markersize=5, linewidth=1.5,
                                 alpha=0.55, label=label)
            cent_handles.append(h)

        ax_cent.set_ylabel('Centralized planning time (ms)',
                           fontsize=11, color=CENT_COLOR)
        ax_cent.tick_params(axis='y', labelcolor=CENT_COLOR)
        ax_cent.set_ylim(0, max(all_cent_ys) * 1.6)
        ax_cent.legend(handles=cent_handles,
                       title='Centralized planner', title_fontsize=8,
                       loc='upper right', fontsize=9,
                       bbox_to_anchor=(0.99, 0.99))

    # --- Inset: zoomed residual variance (decentralized only) ----------------
    ax_ins = ax_dec.inset_axes([0.54, 0.05, 0.43, 0.45])
    all_dec_ys = []
    for n_drones, points in sorted(by_fleet.items()):
        points.sort()
        xs    = [p[0] for p in points]
        ys    = [p[1] for p in points]
        yerrs = [p[2] for p in points]
        all_dec_ys.extend(ys)
        color = FLEET_COLORS.get(n_drones, 'gray')
        ax_ins.errorbar(xs, ys, yerr=yerrs, fmt='o', color=color,
                        capsize=3, markersize=4, linewidth=0)
        ax_ins.plot(xs, ys, '--', color=color, linewidth=1.0, alpha=0.7)
    if all_dec_ys:
        pad = max(1.0, (max(all_dec_ys) - min(all_dec_ys)) * 0.1)
        ax_ins.set_ylim(min(all_dec_ys) - pad, max(all_dec_ys) + pad)
    ax_ins.set_xlabel('Waypoints', fontsize=7)
    ax_ins.set_title('Zoomed residual variance', fontsize=8)
    ax_ins.grid(True, linestyle='--', alpha=0.4)
    ax_ins.yaxis.set_major_locator(ticker.MaxNLocator(nbins=5))

    fig.tight_layout()
    if save_path:
        fig.savefig(save_path, dpi=150, bbox_inches='tight')
        print(f'[plot] saved → {save_path}')
    else:
        plt.show()


# ---------------------------------------------------------------------------
# CSV export
# ---------------------------------------------------------------------------

def save_csv(planner_results: List[Dict],
             auction_results: List[Dict],
             csv_path: Path) -> None:
    import csv
    rows = []
    for r in planner_results:
        rows.append({'type': 'centralized_planner', 'n_areas': r['n_areas'],
                     'n_drones': r.get('n_drones', ''),
                     'arena_half': r.get('arena_half', ARENA_HALF),
                     'plugin': r.get('plugin', 'binpat'),
                     'n_waypoints': r['n_waypoints'],
                     'mean_ms': r['mean_ms'], 'std_ms': r['std_ms'],
                     'n': r.get('n', N_PLANNER_REPS)})
    for r in auction_results:
        rows.append({'type': r.get('type', 'decentralized_auction'),
                     'n_areas': r['n_areas'],
                     'n_drones': r['n_drones'],
                     'arena_half': r.get('arena_half', ARENA_HALF),
                     'plugin': r.get('plugin', AUCTION_PLUGIN),
                     'n_waypoints': r['n_waypoints'],
                     'median_ms': r.get('median_ms', float('nan')),
                     'mean_ms': r['mean_ms'], 'std_ms': r['std_ms'],
                     'n': r['n']})
    fields = ['type', 'n_areas', 'n_drones', 'arena_half', 'plugin', 'n_waypoints',
              'median_ms', 'mean_ms', 'std_ms', 'n']
    with open(csv_path, 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    print(f'[csv]  saved → {csv_path}')


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def load_csv(csv_path: Path):
    """Load previously saved benchmark results from a CSV file."""
    import csv
    planner_results, auction_results = [], []
    with open(csv_path, newline='') as f:
        for row in csv.DictReader(f):
            if row['type'] == 'centralized_planner':
                planner_results.append({
                    'n_areas':     int(row['n_areas']),
                    'n_drones':    int(row['n_drones']) if row.get('n_drones') else None,
                    'arena_half':  float(row['arena_half']) if row.get('arena_half') else ARENA_HALF,
                    'plugin':      row.get('plugin', 'binpat'),
                    'n_waypoints': int(row['n_waypoints']),
                    'mean_ms':     float(row['mean_ms']),
                    'std_ms':      float(row['std_ms']),
                })
            elif row['type'] in ('decentralized_auction', 'cbba'):
                auction_results.append({
                    'type':       row['type'],
                    'n_areas':    int(row['n_areas']),
                    'n_drones':   int(row['n_drones']),
                    'arena_half': float(row['arena_half']) if row.get('arena_half') else ARENA_HALF,
                    'plugin':     row.get('plugin', AUCTION_PLUGIN),
                    'n_waypoints':int(row['n_waypoints']),
                    'median_ms':  float(row['median_ms']) if row['median_ms'] else float('nan'),
                    'mean_ms':    float(row['mean_ms']),
                    'std_ms':     float(row['std_ms']),
                    'n':          int(row['n']),
                })
    return planner_results, auction_results


def main() -> None:
    parser = argparse.ArgumentParser(
        description='Computational efficiency: centralized planner vs. '
                    'decentralized auction (live ROS2 nodes)')
    parser.add_argument('--no-plot', action='store_true',
                        help='Skip the matplotlib figure')
    parser.add_argument('--save-fig', type=Path, default=None,
                        help='Save figure to path instead of displaying')
    parser.add_argument('--save-csv', type=Path, default=None,
                        help='Export results to a CSV file')
    parser.add_argument('--append', action='store_true',
                        help='Merge new results into an existing --save-csv file '
                             'instead of overwriting it. Rows with the same '
                             '(type, n_drones, arena_half, n_areas, plugin) key '
                             'are replaced; all other existing rows are kept.')
    parser.add_argument('--from-csv', type=Path, default=None,
                        help='Load previously saved results from CSV and plot '
                             '(skips all benchmarks)')
    parser.add_argument('--debug-nodes', action='store_true',
                        help='Show auction/CA node stdout/stderr for troubleshooting')
    parser.add_argument('--modes', nargs='+',
                        choices=['centralized', 'auction', 'cbba'],
                        default=['centralized', 'auction'],
                        help='Which benchmarks to run (default: centralized auction). '
                             'centralized — BackAndForce + Binpat planner (no ROS); '
                             'auction — decentralized greedy_sequential auction (ROS2); '
                             'cbba — decentralized CBBA auction (ROS2). '
                             'Multiple values may be combined, e.g. '
                             '--modes centralized cbba')
    parser.add_argument('--fleet-sizes', type=int, nargs='+', default=FLEET_SIZES,
                        help=f'Fleet sizes to benchmark (default: {FLEET_SIZES})')
    parser.add_argument('--area-counts', type=int, nargs='+', default=AREA_COUNTS,
                        help=f'Area/item counts to benchmark (default: {AREA_COUNTS})')
    parser.add_argument('--arena-sizes', type=float, nargs='+', default=ARENA_SIZES,
                        help=f'Arena half-sizes in metres to benchmark '
                             f'(default: {ARENA_SIZES}; '
                             f'arena_half=10 → 20×20 m² arena)')
    parser.add_argument('--auction-reps', type=int, default=N_AUCTION_REPS,
                        help=f'Timing reps per auction config (default: {N_AUCTION_REPS})')
    parser.add_argument('--planner-reps', type=int, default=N_PLANNER_REPS,
                        help=f'Timing reps per planner config (default: {N_PLANNER_REPS})')
    parser.add_argument('--use-powell', action='store_true',
                        help='Use Powell optimization in centralized Binpat allocation '
                             '(replicates Luna et al. full Powell-BINPAT pipeline). '
                             'Only applies to the centralized mode.')
    parser.add_argument('--startup-wait', type=float, default=NODE_STARTUP_WAIT,
                        help=f'Seconds to wait for auction nodes to start '
                             f'(default: {NODE_STARTUP_WAIT})')
    parser.add_argument('--plugin', type=str, default=AUCTION_PLUGIN,
                        help=f'Plugin override for the auction mode '
                             f'(default: {AUCTION_PLUGIN}). '
                             f'Has no effect on cbba mode, which always uses '
                             f'plugin={CBBA_PLUGIN}.')
    args = parser.parse_args()

    modes = set(args.modes)

    if args.from_csv:
        planner_results, auction_results = load_csv(args.from_csv)
        print(f'[csv]  loaded {len(planner_results)} planner + '
              f'{len(auction_results)} auction rows from {args.from_csv}')
    else:
        global _DEBUG_NODES
        _DEBUG_NODES = args.debug_nodes

        # 1. Centralized planner benchmark (offline, no ROS)
        planner_results = []
        if 'centralized' in modes:
            planner_results = run_planner_benchmark(
                args.area_counts, args.fleet_sizes, args.arena_sizes,
                n_reps=args.planner_reps, use_powell=args.use_powell,
            )
        else:
            print('[centralized] skipped (not in --modes)')

        # 2. Decentralized auction benchmarks (live ROS2 nodes)
        auction_results = []
        if 'auction' in modes:
            print(f'\n[auction] Timing greedy auction '
                  f'(plugin: {args.plugin}, startup_wait: {args.startup_wait}s)...')
            auction_results += run_auction_benchmark(
                fleet_sizes=args.fleet_sizes,
                area_counts=args.area_counts,
                arena_sizes=args.arena_sizes,
                plugin=args.plugin,
                config_file=_PLUGIN_CONFIG.get(args.plugin),
            )
        if 'cbba' in modes:
            print(f'\n[cbba] Timing CBBA auction '
                  f'(startup_wait: {args.startup_wait}s)...')
            auction_results += run_auction_benchmark(
                fleet_sizes=args.fleet_sizes,
                area_counts=args.area_counts,
                arena_sizes=args.arena_sizes,
                plugin=CBBA_PLUGIN,
                config_file=_PLUGIN_CONFIG[CBBA_PLUGIN],
            )
        if not {'auction', 'cbba'} & modes:
            print('[auction] skipped (not in --modes)')

        # 3. Print table
        print_table(planner_results, auction_results)

        # 4. CSV
        if args.save_csv:
            if args.append and args.save_csv.exists():
                existing_planner, existing_auction = load_csv(args.save_csv)
                # Merge: new rows win on identical keys; old rows with different
                # keys are kept.  Key = (type, n_drones, arena_half, n_areas, plugin)
                def _row_key(r, rtype):
                    return (rtype,
                            r.get('n_drones'), r.get('arena_half', ARENA_HALF),
                            r.get('n_areas'),  r.get('plugin', ''))
                planner_map = {_row_key(r, 'centralized_planner'): r
                               for r in existing_planner}
                auction_map = {_row_key(r, r.get('type', 'decentralized_auction')): r
                               for r in existing_auction}
                for r in planner_results:
                    planner_map[_row_key(r, 'centralized_planner')] = r
                for r in auction_results:
                    auction_map[_row_key(r, r.get('type', 'decentralized_auction'))] = r
                planner_results = list(planner_map.values())
                auction_results = list(auction_map.values())
                print(f'[csv]  appended → {len(planner_results)} planner + '
                      f'{len(auction_results)} auction rows total')
            save_csv(planner_results, auction_results, args.save_csv)

    # 5. Figure
    if not args.no_plot:
        plot_comparison(planner_results, auction_results, save_path=args.save_fig)


if __name__ == '__main__':
    main()
