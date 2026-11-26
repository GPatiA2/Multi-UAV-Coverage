"""
KB Monitor event handlers — column-aware reorder variant with global re-auction on panel failure.

Identical to kb_handlers_pause_colaware.py EXCEPT for on_panel_anomaly: instead of
rebuilding only the owner drone's mission (go_to anomaly panel + remaining waypoints),
this variant triggers a full fleet re-auction.  When a panel anomaly is detected:

  1. Every drone pauses immediately.
  2. The drone that owns the failed panel acts as coordinator:
       - Collects all remaining (unfinished) waypoints from every drone's KB.
       - Adds the failed panel back (it was inspected/finished but needs re-inspection).
       - Strips stale assignedTo / xCoord / yCoord facts from every drone's KB.
       - Launches a new auction with all remaining waypoints and all drones as bidders.
  3. on_auction_completed fires on each drone after the auction, building a fresh
     column-aware follow_path mission from the newly assigned waypoints.

COL_ORIENTATION_DEG / COL_SPACING must match the target experiment's
world.orientation / street_spacing (see specs/.tui_<experiment>_spec.yaml).

Run options
-----------
run_experiments.py writes <project>/.kb_handler_opts.json before each simulated
run; it is re-read on every handler call, so one stack serves every method:

    {"height": 5.0, "speed": 2.0,            # flight params (mission Area layer)
     "col_orientation": 90.0, "col_spacing": 2.0,
     "path_lock": true,      # false: plain go_to per waypoint (path-lock ablation)
     "recovery": true,       # false: failed drone lands, its waypoints are dropped
     "route_order": "col",   # "allocator": follow the allocator's own route
                             #   (<point> pathRank "<rank>" facts), else column-aware
     "recovery_allocator": "auction",  # "oracle": Type I recovery re-plans every
                             #   uninspected waypoint with the OR-Tools min-max VRP
     "oracle_time_limit": 5.0}

Missing file or keys fall back to the constants below (real-flight defaults).
"""

import json
import math
import os
import threading
import time

from as2_msgs.msg import MissionUpdate
from as2_python_api.kb_monitor.kb_event_handler import KBHandlerContext

FOLLOW_PATH_SPEED = 1.0  # m/s
FOLLOW_PATH_HEIGHT = 1.5 # meters

# Must match the target experiment's world.orientation / world.street_spacing
COL_ORIENTATION_DEG = 90.0
COL_SPACING = 1.0

_OPTS_FILE = os.environ.get(
    'KB_HANDLER_OPTS',
    os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '.kb_handler_opts.json'))


# Interpreter path for oracle/minmax_vrp.py: OR-Tools lives in its own --target
# directory so it never shadows the ROS Python's packages (protobuf etc.).
ORACLE_PYTHONPATH = os.environ.get('ORACLE_PYTHONPATH', '/root/venvs/oracle')
ORACLE_RANK_PREFIX = '999999'  # above any auction's sequence number
ORACLE_SCRIPT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'oracle',
                             'minmax_vrp.py')


def _opts() -> dict:
    try:
        with open(_OPTS_FILE) as fh:
            return json.load(fh)
    except (OSError, ValueError):
        return {}


def _col_coords(x: float, y: float) -> tuple:
    """Rotate (x, y) into the planner's frame, returning (col_coord, along_coord).

    col_coord is constant within a column (the grouping dimension).
    along_coord varies along the column (the traversal dimension).

    At θ=0:  col_coord = x,  along_coord = y  → vertical columns, swept N-S.
    At θ=90: col_coord = -y, along_coord = x  → horizontal bands, swept W-E.
    """
    theta = math.radians(float(_opts().get('col_orientation', COL_ORIENTATION_DEG)))
    col_coord = x * math.cos(theta) - y * math.sin(theta)
    along_coord = x * math.sin(theta) + y * math.cos(theta)
    return col_coord, along_coord


def _group_into_cols(points: list) -> list:
    """Cluster points (each [x, y, z]) into columns by col_coord, tolerance COL_SPACING/2."""
    annotated = sorted(
        ((*(_col_coords(p[0], p[1])), p) for p in points),
        key=lambda t: t[0],
    )
    spacing = float(_opts().get('col_spacing', COL_SPACING))
    cols = []
    current = [annotated[0]]
    for item in annotated[1:]:
        if abs(item[0] - current[-1][0]) <= spacing / 2:
            current.append(item)
        else:
            cols.append(current)
            current = [item]
    cols.append(current)
    return cols


def _col_aware_path(points: list, start_pos: list) -> list:
    """Order points column-by-column (never crossing an unvisited column), serpentine within columns."""
    if not points:
        return []

    cols = _group_into_cols(points)
    for col in cols:
        col.sort(key=lambda t: t[1])  # sort by along_coord within each column

    start_col, _ = _col_coords(start_pos[0], start_pos[1])
    cols.sort(key=lambda col: abs(sum(t[0] for t in col) / len(col) - start_col))

    path = []
    prev_end = start_pos
    for col in cols:
        first_pt, last_pt = col[0][2], col[-1][2]
        d_first = (first_pt[0] - prev_end[0]) ** 2 + (first_pt[1] - prev_end[1]) ** 2
        d_last = (last_pt[0] - prev_end[0]) ** 2 + (last_pt[1] - prev_end[1]) ** 2
        ordered = list(reversed(col)) if d_last < d_first else col
        path.extend(t[2] for t in ordered)
        prev_end = path[-1]
    return path


def _allocator_path(ctx: KBHandlerContext, assigned: list, height: float, prefix: str = ''):
    """Order points by the allocator's own route (pathRank facts), or None if unranked.

    Ranks are zero-padded strings "<auction seq><position>", so lexicographic order
    keeps earlier auctions' routes first and each route in the allocator's order.
    """
    ranks = {r['point']: r['rank'].strip('"')
             for r in ctx.query([f'?point assignedTo {ctx.drone_namespace}',
                                 '?point pathRank ?rank'])}
    ranks = {p: r for p, r in ranks.items() if r.startswith(prefix)}
    if any(r['point'] not in ranks for r in assigned):
        missing = sum(r['point'] not in ranks for r in assigned)
        print(f'[kb_monitor] {ctx.drone_namespace}: {missing}/{len(assigned)} points without '
              f'pathRank — falling back to column-aware order')
        return None
    ordered = sorted(assigned, key=lambda r: ranks[r['point']])
    return [[float(r['x']), float(r['y']), height] for r in ordered]


def on_auction_started(bindings: list, ctx: KBHandlerContext) -> None:
    """Stop the running mission so the drone hovers while the auction runs."""
    print(f'[kb_monitor] {ctx.drone_namespace}: auction started detected')

    status = ctx.query([f'{ctx.drone_namespace} droneStatus ?status'])
    if status:
        print(
            f'[kb_monitor] {ctx.drone_namespace}: no droneStatus found, cannot confirm auction start'
        )
        return

    msg = MissionUpdate()
    msg.drone_id = ctx.drone_namespace
    msg.mission_id = ctx.mission_status.mission_id
    msg.action = MissionUpdate.PAUSE
    ctx.publish_mission_update(msg)
    print(f'[kb_monitor] {ctx.drone_namespace}: auction started - mission paused')


def _send_land_mission(ctx: KBHandlerContext) -> None:
    """Send an EXECUTE mission that only lands the drone (no re-auction)."""
    mission = {'target': ctx.drone_namespace, 'plan': [{'behavior': 'land', 'args': {}}]}
    exec_msg = MissionUpdate()
    exec_msg.drone_id = ctx.drone_namespace
    exec_msg.mission_id = 2
    exec_msg.action = MissionUpdate.EXECUTE
    exec_msg.mission = json.dumps(mission)
    ctx.publish_mission_update(exec_msg)
    print(f'[kb_monitor] {ctx.drone_namespace}: sent land-only mission')


def on_drone_failure(bindings: list, ctx: KBHandlerContext) -> None:
    """Spawn a recovery thread so the KB monitor callback returns immediately."""
    failed_drone = bindings[0]['drone']
    threading.Thread(target=_do_failure_recovery, args=(ctx, failed_drone), daemon=True).start()


def _do_failure_recovery(ctx: KBHandlerContext, failed_drone: str) -> None:
    if ctx.drone_namespace != failed_drone:
        return
    if not _opts().get('recovery', True):
        # No-recovery lower bound: the failed drone's waypoints are never reassigned.
        print(f'[kb_monitor] {ctx.drone_namespace}: drone failure — recovery disabled, landing')
        _send_land_mission(ctx)
        return
    if _opts().get('recovery_allocator') == 'oracle':
        _do_oracle_recovery(ctx)
        return
    mid = ctx.mission_status.mission_id if ctx.mission_status else 0
    pause_msg = MissionUpdate()
    pause_msg.drone_id = ctx.drone_namespace
    pause_msg.mission_id = mid
    pause_msg.action = MissionUpdate.PAUSE
    ctx.publish_mission_update(pause_msg)
    print(f'[kb_monitor] {ctx.drone_namespace}: drone failure detected - mission paused')
    time.sleep(3.0)  # wait for in-flight gotos to reach their waypoints (travel time can be 1-3s)

    assigned = ctx.query(
        [
            f'?point assignedTo {ctx.drone_namespace}',
            '?point xCoord ?x',
            '?point yCoord ?y',
        ]
    )

    finished = ctx.query(
        [
            f'?point assignedTo {ctx.drone_namespace}',
            '?goto status finished',
            '?goto to ?point',
            '?point xCoord ?x',
            '?point yCoord ?y',
        ]
    )

    finished_points = [{'point': r['point'], 'x': r['x'], 'y': r['y']} for r in finished]

    assigned = [
        r
        for r in assigned
        if not any(
            r['point'] == f['point'] and r['x'] == f['x'] and r['y'] == f['y']
            for f in finished_points
        )
    ]

    print(f'[kb_monitor] {ctx.drone_namespace}: points not completed: {assigned}')

    if not assigned:
        print(
            f'[kb_monitor] {ctx.drone_namespace}: no assigned points found, nothing to re-auction'
        )
        _send_land_mission(ctx)
        return

    failed_drones = {b['drone'] for b in ctx.query(['?drone droneStatus ?s'])
                     if b.get('s') == 'failed'}
    bidders = [ns for ns in ctx.get_active_namespaces()
               if ns != ctx.drone_namespace and ns not in failed_drones]

    if not bidders:
        print(f'[kb_monitor] {ctx.drone_namespace}: no available bidders for re-auction')
        _send_land_mission(ctx)
        return

    elements = [
        {
            'name': r['point'],
            'feature_names': ['x', 'y'],
            'features': [float(r['x']), float(r['y'])],
        }
        for r in assigned
    ]

    for r in assigned:
        ctx.remove_fact(f"{r['point']} assignedTo ?d")
        ctx.remove_fact(f"{r['point']} xCoord ?x")
        ctx.remove_fact(f"{r['point']} yCoord ?y")
        ctx.remove_fact(f"{r['point']} pathRank ?r")

    mission = {
        'target': ctx.drone_namespace,
        'plan': [
            {
                'behavior': 'auction',
                'args': {
                    'name': 'failure_recovery_auction',
                    'elements': elements,
                    'auction_type': 'coordinate_item',
                    'bidders': bidders,
                    'wait': False,
                },
            },
            {'behavior': 'land', 'args': {}},
        ],
    }

    exec_msg = MissionUpdate()
    exec_msg.drone_id = ctx.drone_namespace
    exec_msg.mission_id = 2
    exec_msg.action = MissionUpdate.EXECUTE
    exec_msg.mission = json.dumps(mission)
    ctx.publish_mission_update(exec_msg)
    print(
        f'[kb_monitor] {ctx.drone_namespace}: sent re-auction mission '
        f'for {len(elements)} point(s) to bidders {bidders}'
    )


def _uninspected(query, drone: str) -> list:
    """Points assigned to `drone` with no finished goto in the KB behind `query`."""
    assigned = query([f'?point assignedTo {drone}', '?point xCoord ?x', '?point yCoord ?y'])
    finished = {r['point'] for r in query([f'?point assignedTo {drone}',
                                           '?goto status finished', '?goto to ?point'])}
    return [r for r in assigned if r['point'] not in finished]


def _do_oracle_recovery(ctx: KBHandlerContext) -> None:
    """Upper-bound recovery: omniscient centralized re-plan with OR-Tools.

    Freezes every survivor, gathers all uninspected waypoints (the failed drone's
    and each survivor's own, from each survivor's KB), solves the min-max open
    VRP from the survivors' current poses, rewrites the assignment in every
    survivor's KB and triggers on_auction_completed on each of them, which then
    follows the oracle's route (pathRank). The solve time is published as an
    `oracle solveTime` fact so the analysis can discount it from the makespan.
    Bypasses the gateway on purpose: it is a bound, not a deployable method.
    """
    import subprocess
    from geometry_msgs.msg import PoseStamped
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    from as2_python_api.kb_monitor.kb_event_handler import _QueryHelper

    me = ctx.drone_namespace
    failed = {b['drone'] for b in ctx.query(['?drone droneStatus ?s']) if b.get('s') == 'failed'}
    survivors = sorted(ns for ns in ctx.get_active_namespaces() if ns != me and ns not in failed)
    if not survivors:
        print(f'[kb_monitor] {me}: oracle — no survivors')
        _send_land_mission(ctx)
        return

    peers, poses, pubs = {}, {}, {}
    for ns in survivors:
        h = _QueryHelper(f'/{ns}/kb/query')
        peers[ns] = h
        pubs[ns] = {
            'mission': h._node.create_publisher(MissionUpdate, f'/{ns}/mission_update', 10),
            'add': h._node.create_publisher(String, f'/{ns}/kb/add_fact', 10),
            'remove': h._node.create_publisher(String, f'/{ns}/kb/remove_fact', 10),
        }
        h._node.create_subscription(
            PoseStamped, f'/{ns}/self_localization/pose',
            lambda m, _ns=ns: poses.__setitem__(_ns, [m.pose.position.x, m.pose.position.y]),
            qos_profile_sensor_data)
    time.sleep(0.5)  # publishers/subscriptions discover their peers

    for ns in survivors:
        pause = MissionUpdate()
        pause.drone_id, pause.action = ns, MissionUpdate.PAUSE
        pause.mission_id = 0
        pubs[ns]['mission'].publish(pause)
    deadline = time.time() + 3.0
    while len(poses) < len(survivors) and time.time() < deadline:
        time.sleep(0.05)
    time.sleep(0.5)  # let the paused drones settle, then take their poses
    starts = {ns: list(poses[ns]) for ns in survivors if ns in poses}

    points = {r['point']: [float(r['x']), float(r['y'])] for r in _uninspected(ctx.query, me)}
    for ns in survivors:
        for r in _uninspected(peers[ns].query, ns):
            points[r['point']] = [float(r['x']), float(r['y'])]
    print(f'[kb_monitor] {me}: oracle — re-planning {len(points)} waypoints over {survivors}')

    req = json.dumps({'starts': starts, 'points': points,
                      'time_limit': float(_opts().get('oracle_time_limit', 5.0))})
    env = {**os.environ, 'PYTHONPATH': ORACLE_PYTHONPATH}
    out = subprocess.run(['python3', ORACLE_SCRIPT], input=req, capture_output=True,
                         text=True, env=env, timeout=120)
    if out.returncode != 0:
        print(f'[kb_monitor] {me}: oracle failed ({out.stderr[-300:]}) — falling back to auction')
        for h in peers.values():
            h.destroy()
        return
    res = json.loads(out.stdout)
    print(f'[kb_monitor] {me}: oracle {res["status"]} max_route={res["max_route_m"]:.1f} m '
          f'solve={res["solve_s"]:.2f} s  {dict((k, len(v)) for k, v in res["routes"].items())}')

    owner = {p: ns for ns, route in res['routes'].items() for p in route}
    seq = int(time.time())
    # knowledge_core removes one statement per message, so clear with two
    # wildcard patterns and re-add the untouched (inspected) assignments, which
    # on_panel_anomaly still needs to find a panel's coordinator.
    keep = {ns: [(r['p'], r['d']) for r in peers[ns].query(['?p assignedTo ?d'])
                 if r['p'] not in points] for ns in survivors}
    for ns in survivors:
        for pattern in ('?p assignedTo ?d', '?p pathRank ?r'):
            rm = String()
            rm.data = pattern
            pubs[ns]['remove'].publish(rm)
    time.sleep(0.3)
    for ns in survivors:
        facts = [f'{p} assignedTo {d}' for p, d in keep[ns]]
        for p, (x, y) in points.items():
            facts += [f'{p} xCoord "{x:.6f}"', f'{p} yCoord "{y:.6f}"',
                      f'{p} assignedTo {owner.get(p, ns)}']
        for k, p in enumerate(res['routes'].get(ns, [])):
            facts.append(f'{p} pathRank "{ORACLE_RANK_PREFIX}{seq % 10 ** 6:06d}{k:06d}"')
        add = String()
        add.data = '\n'.join(facts)
        pubs[ns]['add'].publish(add)
    ctx.add_fact(f'oracle solveTime "{res["solve_s"]:.3f}"')
    time.sleep(0.5)  # facts must land before the completion trigger
    for ns in survivors:
        done = String()
        done.data = f'{ns} auctionStatus completed'
        pubs[ns]['add'].publish(done)
    time.sleep(0.5)
    for h in peers.values():
        h.destroy()
    _send_land_mission(ctx)


def on_panel_anomaly(bindings: list, ctx: KBHandlerContext) -> None:
    """Re-auction only the failing panel waypoint.

    ``panelStatus anomaly`` propagates to every drone's KB, so this handler
    fires on all drones.  Only the drone that currently owns the failed panel
    (coordinator) takes action.

    Non-coordinators do NOT stop themselves here — they will be paused by
    ``on_auction_started`` when the coordinator broadcasts the auction.  Stopping
    unconditionally caused permanent stalls when the fact was injected only into a
    non-owner drone's KB (no coordinator ever fired → no auction → drone stuck).
    """
    panel_id = bindings[0]['panel']
    mid = ctx.mission_status.mission_id if ctx.mission_status else 0

    panel_result = ctx.query([
        f'{panel_id} assignedTo {ctx.drone_namespace}',
        f'{panel_id} xCoord ?x',
        f'{panel_id} yCoord ?y',
    ])

    if not panel_result:
        print(f'[kb_monitor] {ctx.drone_namespace}: panel anomaly for {panel_id} — not coordinator, no action')
        return

    # --- Coordinator path: stop own mission, then launch re-auction ---
    stop_msg = MissionUpdate()
    stop_msg.drone_id = ctx.drone_namespace
    stop_msg.mission_id = mid
    stop_msg.action = MissionUpdate.STOP
    ctx.publish_mission_update(stop_msg)
    panel_x = float(panel_result[0]['x'])
    panel_y = float(panel_result[0]['y'])

    # Clear the panel's inspection-completion record so on_auction_completed does not
    # treat it as already visited and silently drop it from the re-inspection mission.
    panel_goto = ctx.query([f'?goto to {panel_id}', '?goto status finished'])
    for r in panel_goto:
        ctx.remove_fact(f"{r['goto']} status finished")
        ctx.remove_fact(f"{r['goto']} to {panel_id}")
    print(f'[kb_monitor] {ctx.drone_namespace}: cleared {len(panel_goto)} finished record(s) for {panel_id}')

    # Remove the stale panel assignment so on_auction_completed won't double-count
    # it if this drone wins the re-auction.
    ctx.remove_fact(f'{panel_id} assignedTo ?d')
    ctx.remove_fact(f'{panel_id} pathRank ?r')

    all_ns = list(set(ctx.get_active_namespaces()) | {ctx.drone_namespace})

    elements = [
        {
            'name': panel_id,
            'feature_names': ['x', 'y'],
            'features': [panel_x, panel_y],
        }
    ]

    mission = {
        'target': ctx.drone_namespace,
        'plan': [{
            'behavior': 'auction',
            'args': {
                'name': 'panel_anomaly_reauction',
                'elements': elements,
                'auction_type': 'coordinate_item',
                'bidders': all_ns,
                'wait': False,
            },
        }],
    }

    exec_msg = MissionUpdate()
    exec_msg.drone_id = ctx.drone_namespace
    exec_msg.mission_id = mid + 2
    exec_msg.action = MissionUpdate.EXECUTE
    exec_msg.mission = json.dumps(mission)
    ctx.publish_mission_update(exec_msg)
    print(
        f'[kb_monitor] {ctx.drone_namespace}: panel re-auction launched — '
        f'{panel_id} @ ({panel_x:.2f}, {panel_y:.2f}), bidders: {all_ns}'
    )


def on_auction_completed(bindings: list, ctx: KBHandlerContext) -> None:
    """Build a follow_path mission through all KB-assigned points, ordered column-by-column."""
    print(f'[kb_monitor] {ctx.drone_namespace}: auction completed - building follow_path mission')

    print(f'[kb_monitor] {ctx.drone_namespace}: removing auctionStatus facts from KB')
    ctx.remove_fact(f'{ctx.drone_namespace} auctionStatus ?status')

    # If a drone raced through an anomalous panel before the STOP landed, its
    # goto-finished record would cause on_auction_completed to skip re-inspection.
    # Fix: strip those records now so the panel is included in the new mission.
    anomaly_panels = ctx.query([
        '?panel panelStatus anomaly',
        f'?panel assignedTo {ctx.drone_namespace}',
    ])
    for r in anomaly_panels:
        stale = ctx.query([f'?goto to {r["panel"]}', '?goto status finished'])
        for sg in stale:
            ctx.remove_fact(f"{sg['goto']} status finished")
            ctx.remove_fact(f"{sg['goto']} to {r['panel']}")
        ctx.remove_fact(f"{r['panel']} panelStatus anomaly")
        print(f'[kb_monitor] {ctx.drone_namespace}: cleared race-condition finished record(s) for anomaly panel {r["panel"]}')

    assigned = ctx.query(
        [
            f'?point assignedTo {ctx.drone_namespace}',
            '?point xCoord ?x',
            '?point yCoord ?y',
        ]
    )

    finished = ctx.query(
        [
            f'?point assignedTo {ctx.drone_namespace}',
            '?goto status finished',
            '?goto to ?point',
            '?point xCoord ?x',
            '?point yCoord ?y',
        ]
    )

    finished_points = [{'point': r['point'], 'x': r['x'], 'y': r['y']} for r in finished]

    assigned = [
        r
        for r in assigned
        if not any(
            r['point'] == f['point'] and r['x'] == f['x'] and r['y'] == f['y']
            for f in finished_points
        )
    ]

    if not assigned:
        print(
            f'[kb_monitor] {ctx.drone_namespace}: auction completed but no assigned points found'
        )
        return

    opts = _opts()
    height = float(opts.get('height', FOLLOW_PATH_HEIGHT))
    speed = float(opts.get('speed', FOLLOW_PATH_SPEED))
    path = [[float(r['x']), float(r['y']), height] for r in assigned]

    pos_x = ctx.pose.pose.position.x
    pos_y = ctx.pose.pose.position.y
    print(f'[kb_monitor] {ctx.drone_namespace}: assigned points before sorting: {path}')

    sorted_path = None
    if opts.get('route_order') == 'allocator':
        sorted_path = _allocator_path(ctx, assigned, height)
    elif opts.get('recovery_allocator') == 'oracle':
        # Initial auction routes stay column-aware (as in 'decentralized'); only
        # routes written by the oracle are followed as given.
        sorted_path = _allocator_path(ctx, assigned, height, prefix=ORACLE_RANK_PREFIX)
    if sorted_path is None:
        sorted_path = _col_aware_path(path, [pos_x, pos_y, height])

    # Path-lock ablation: plain go_to skips the pairwise segment lock entirely.
    behavior = 'collision_avoidance' if opts.get('path_lock', True) else 'go_to'
    plan = [
        {
            'behavior': behavior,
            'args': {
                'x': pt[0],
                'y': pt[1],
                'z': pt[2],
                'speed': speed,
            },
        }
        for pt in sorted_path
    ]

    mission = {'target': ctx.drone_namespace, 'plan': plan}

    msg = MissionUpdate()
    msg.drone_id = ctx.drone_namespace
    msg.mission_id = ctx.mission_status.mission_id + 1 if ctx.mission_status else 1
    msg.action = MissionUpdate.EXECUTE
    msg.mission = json.dumps(mission)
    ctx.publish_mission_update(msg)
    print(
        f'[kb_monitor] {ctx.drone_namespace}: sent {len(sorted_path)} go_to mission(s): {sorted_path}'
    )
