"""
KB Monitor event handlers — row-aware reorder variant with global re-auction on panel failure.

Identical to kb_handlers_reauction_colaware.py EXCEPT for the path-ordering strategy:
this variant groups waypoints into N-S rows (x-strips) instead of E-W columns (y-bands).

When a panel anomaly is detected the same re-auction flow applies:

  1. Every drone pauses immediately.
  2. The drone that owns the failed panel acts as coordinator:
       - Collects all remaining (unfinished) waypoints from every drone's KB.
       - Adds the failed panel back (it was inspected/finished but needs re-inspection).
       - Strips stale assignedTo / xCoord / yCoord facts from every drone's KB.
       - Launches a new auction with all remaining waypoints and all drones as bidders.
  3. on_auction_completed fires on each drone after the auction, building a fresh
     row-aware follow_path mission from the newly assigned waypoints.

ROW_ORIENTATION_DEG / ROW_SPACING must match the target experiment's
world.orientation / street_spacing (see specs/.tui_<experiment>_spec.yaml).
"""

import json
import math
import threading
import time

from as2_msgs.msg import MissionUpdate
from as2_python_api.kb_monitor.kb_event_handler import KBHandlerContext

FOLLOW_PATH_SPEED = 0.5 # m/s
FOLLOW_PATH_HEIGHT = 1.5 # meters

# Must match the target experiment's world.orientation / world.street_spacing
ROW_ORIENTATION_DEG = 0.0   # 0° → vertical N-S strips (group by x, sweep in y) = left-to-right
ROW_SPACING = 1.0           # must be < 2 × world x-spacing between strips


def _row_coords(x: float, y: float) -> tuple:
    """Rotate (x, y) into the planner's frame, returning (row_coord, along_coord).

    row_coord is constant within a row (the grouping dimension).
    along_coord varies along the row (the traversal dimension).

    At θ=0:  row_coord = x,  along_coord = y  → vertical strips (N-S sweeps). ← active
    At θ=90: row_coord = -y, along_coord = x  → horizontal rows (E-W sweeps).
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
        if abs(item[0] - current[-1][0]) < ROW_SPACING / 2:
            current.append(item)
        else:
            rows.append(current)
            current = [item]
    rows.append(current)
    return rows


def _row_aware_path(points: list, start_pos: list) -> list:
    """Order points row-by-row, sweeping monotonically (never doubling back), serpentine within rows."""
    if not points:
        return []

    rows = _group_into_rows(points)
    for row in rows:
        row.sort(key=lambda t: t[1])  # sort by along_coord within each row

    start_row, _ = _row_coords(start_pos[0], start_pos[1])
    center = lambda row: sum(t[0] for t in row) / len(row)

    # Pick the monotone direction (ascending or descending row_coord) whose
    # first row is nearest the drone — eliminates cross-arena jumps.
    rows_asc = sorted(rows, key=center)
    rows_desc = sorted(rows, key=center, reverse=True)
    if abs(center(rows_desc[0]) - start_row) < abs(center(rows_asc[0]) - start_row):
        rows = rows_desc
    else:
        rows = rows_asc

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
    """Build a follow_path mission through all KB-assigned points, ordered row-by-row."""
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
 
    plan.append({'behavior': 'land', 'args': {}})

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
