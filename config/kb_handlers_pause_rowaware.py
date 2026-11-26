"""
KB Monitor event handlers for project_coresense — row-aware reorder variant.

Identical to kb_handlers_pause.py EXCEPT for on_auction_completed's path
reordering: instead of unconstrained nearest-neighbor + 2-opt over raw (x,y)
(which can route a drone diagonally across unvisited rows), this variant
groups a drone's assigned points into the same "rows" the coverage planner
(BackAndForce, see swarm_pylib/back_and_force.py) used to lay them out, and
traverses rows in order — never skipping an unvisited row to shortcut to a
farther one. This is a one-off experimental A/B variant, not a generalized
fix: ROW_ORIENTATION_DEG / ROW_SPACING below must match the world.orientation
/ street_spacing of whichever experiment config this is run against.

Expected KB facts: identical to kb_handlers_pause.py.
"""

import json
import math
import threading
import time

from as2_msgs.msg import MissionUpdate
from as2_python_api.kb_monitor.kb_event_handler import KBHandlerContext

FOLLOW_PATH_SPEED = 2.0  # m/s
FOLLOW_PATH_HEIGHT = 1.5  # meters (z kept constant; auction assigns 2-D points)

# Must match the target experiment's world.orientation / world.street_spacing
# (see specs/.tui_<experiment>_spec.yaml). Verified against No_Fail_Run via
# direct BackAndForce.compute_back_and_force() invocation.
ROW_ORIENTATION_DEG = 90.0
ROW_SPACING = 1.0


def _row_coords(x: float, y: float) -> tuple:
    """Rotate (x, y) into the planner's row frame.

    Returns (row_coord, along_coord): row_coord is constant within a row,
    along_coord varies along the row.
    At theta=90 (orientation=0 missions): row_coord = -y (groups by y-band),
    along_coord = x (sweeps left-to-right within each band).
    """
    theta = math.radians(ROW_ORIENTATION_DEG)
    row_coord = x * math.cos(theta) - y * math.sin(theta)
    along_coord = x * math.sin(theta) + y * math.cos(theta)
    return row_coord, along_coord


def _group_into_rows(points: list) -> list:
    """Cluster points (each [x, y, z]) into rows by row_coord, tolerance ROW_SPACING/2."""
    annotated = sorted(
        ((*(_row_coords(p[0], p[1])), p) for p in points),
        key=lambda t: t[0],
    )
    rows = []
    current = [annotated[0]]
    for item in annotated[1:]:
        if abs(item[0] - current[-1][0]) <= ROW_SPACING / 2:
            current.append(item)
        else:
            rows.append(current)
            current = [item]
    rows.append(current)
    return rows


def _row_aware_path(points: list, start_pos: list) -> list:
    """Order points row-by-row (never crossing an unvisited row), serpentine within rows."""
    if not points:
        return []

    rows = _group_into_rows(points)
    for row in rows:
        row.sort(key=lambda t: t[1])  # sort by along_coord

    start_row, _ = _row_coords(start_pos[0], start_pos[1])
    rows.sort(key=lambda row: abs(sum(t[0] for t in row) / len(row) - start_row))

    path = []
    prev_end = start_pos
    for row in rows:
        first_pt, last_pt = row[0][2], row[-1][2]
        d_first = (first_pt[0] - prev_end[0]) ** 2 + (first_pt[1] - prev_end[1]) ** 2
        d_last = (last_pt[0] - prev_end[0]) ** 2 + (last_pt[1] - prev_end[1]) ** 2
        ordered = list(reversed(row)) if d_last < d_first else row
        path.extend(t[2] for t in ordered)
        prev_end = path[-1]
    return path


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
    mid = ctx.mission_status.mission_id if ctx.mission_status else 0
    stop_msg = MissionUpdate()
    stop_msg.drone_id = ctx.drone_namespace
    stop_msg.mission_id = mid
    stop_msg.action = MissionUpdate.STOP
    ctx.publish_mission_update(stop_msg)
    print(f'[kb_monitor] {ctx.drone_namespace}: drone failure detected - mission stopped')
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

    started_gotos = ctx.query(['?goto status started'])
    for r in started_gotos:
        ctx.remove_fact(f"{r['goto']} status started")
        ctx.remove_fact(f"{r['goto']} to ?p")
    if started_gotos:
        print(
            f'[kb_monitor] {ctx.drone_namespace}: cleared {len(started_gotos)} stale goto started fact(s)'
        )


def on_panel_anomaly(bindings: list, ctx: KBHandlerContext) -> None:
    """Re-inspect a panel, then continue with all remaining unvisited waypoints (row-aware)."""
    panel_id = bindings[0]['panel']

    panel_result = ctx.query([
        f'{panel_id} assignedTo {ctx.drone_namespace}',
        f'{panel_id} xCoord ?x',
        f'{panel_id} yCoord ?y',
    ])

    if not panel_result:
        return

    x, y = float(panel_result[0]['x']), float(panel_result[0]['y'])
    print(f'[kb_monitor] {ctx.drone_namespace}: re-inspecting {panel_id} at ({x:.2f}, {y:.2f})')

    assigned = ctx.query([
        f'?point assignedTo {ctx.drone_namespace}',
        '?point xCoord ?x',
        '?point yCoord ?y',
    ])
    finished = ctx.query([
        f'?point assignedTo {ctx.drone_namespace}',
        '?goto status finished',
        '?goto to ?point',
        '?point xCoord ?x',
        '?point yCoord ?y',
    ])
    finished_points = {r['point'] for r in finished}
    remaining = [
        r for r in assigned
        if r['point'] not in finished_points and r['point'] != panel_id
    ]

    remaining_pts = [[float(r['x']), float(r['y']), FOLLOW_PATH_HEIGHT] for r in remaining]
    remaining_path = _row_aware_path(remaining_pts, [x, y, FOLLOW_PATH_HEIGHT])

    plan = [{'behavior': 'go_to', 'args': {'x': x, 'y': y, 'z': FOLLOW_PATH_HEIGHT,
                                            'speed': FOLLOW_PATH_SPEED}}]
    plan += [
        {'behavior': 'collision_avoidance',
         'args': {'x': pt[0], 'y': pt[1], 'z': pt[2], 'speed': FOLLOW_PATH_SPEED}}
        for pt in remaining_path
    ]

    mission = {'target': ctx.drone_namespace, 'plan': plan}
    msg = MissionUpdate()
    msg.drone_id = ctx.drone_namespace
    msg.mission_id = (ctx.mission_status.mission_id + 10) if ctx.mission_status else 10
    msg.action = MissionUpdate.EXECUTE
    msg.mission = json.dumps(mission)
    ctx.publish_mission_update(msg)
    print(
        f'[kb_monitor] {ctx.drone_namespace}: sent reinspect + {len(remaining_path)} '
        f'remaining waypoint(s) for {panel_id}'
    )


def on_auction_completed(bindings: list, ctx: KBHandlerContext) -> None:
    """Build a follow_path mission through all KB-assigned points, ordered row-by-row."""
    print(f'[kb_monitor] {ctx.drone_namespace}: auction completed - building follow_path mission')

    print(f'[kb_monitor] {ctx.drone_namespace}: removing auctionStatus facts from KB')
    ctx.remove_fact(f'{ctx.drone_namespace} auctionStatus ?status')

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

    path = [[float(r['x']), float(r['y']), FOLLOW_PATH_HEIGHT] for r in assigned]

    pos_x = ctx.pose.pose.position.x
    pos_y = ctx.pose.pose.position.y
    print(f'[kb_monitor] {ctx.drone_namespace}: assigned points before sorting: {path}')

    sorted_path = _row_aware_path(path, [pos_x, pos_y, FOLLOW_PATH_HEIGHT])

    plan = [
        {
            'behavior': 'collision_avoidance',
            'args': {
                'x': pt[0],
                'y': pt[1],
                'z': pt[2],
                'speed': FOLLOW_PATH_SPEED,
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
