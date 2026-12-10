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
     "oracle_panel_replan": false,  # with the oracle: a panel anomaly (Type II) is
                             #   also re-planned with OR-Tools, over every uninspected
                             #   waypoint plus the panel, instead of re-auctioning the panel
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


def _rank_facts(query, subject: str = '?p') -> list:
    """Exact '<point> pathRank "<rank>"' facts matching `subject`.

    knowledge_core cannot retract a wildcard whose object is a literal: a removal
    of '<point> pathRank ?r' is silently ignored, so ranks must be removed one by
    one with their exact value.
    """
    var = subject.lstrip('?') if subject.startswith('?') else None
    rows = query([f'{subject} pathRank ?rank'])
    return [f'{r[var] if var else subject} pathRank "{r["rank"].strip(chr(34))}"' for r in rows]


# Last mission_id the handlers sent to this drone, kept on its KBHandlerContext
# (kb_parsing loads this file once per handler, so module globals are not shared
# between handlers). mission_status is published at 2 Hz, so two auctions
# completing close together (e.g. a failure recovery and a panel re-auction) read
# a stale id: the PAUSE between them carried the previous id and was ignored, and
# the second route reused the first one's id, so two missions ran at once and
# their go_to's cancelled each other until both drained.
def _running_mid(ctx: KBHandlerContext) -> int:
    """Id of the mission the drone is executing (or was last sent)."""
    status = ctx.mission_status.mission_id if ctx.mission_status else 0
    return max(status, getattr(ctx, 'sent_mission_id', 0))


def _new_mid(ctx: KBHandlerContext, offset: int = 1) -> int:
    mid = _running_mid(ctx) + offset
    ctx.sent_mission_id = mid
    return mid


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
    msg.mission_id = _running_mid(ctx)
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
        for fact in _rank_facts(ctx.query, r['point']):
            ctx.remove_fact(fact)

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


def _do_oracle_recovery(ctx: KBHandlerContext, extra_points: dict | None = None) -> None:
    """Upper-bound recovery: omniscient centralized re-plan with OR-Tools.

    Freezes every survivor, gathers all uninspected waypoints (the failed drone's
    and each survivor's own, from each survivor's KB), solves the min-max open
    VRP from the survivors' current poses, rewrites the assignment in every
    survivor's KB and triggers on_auction_completed on each of them, which then
    follows the oracle's route (pathRank). The solve time is published as an
    `oracle solveTime` fact so the analysis can discount it from the makespan.
    Bypasses the gateway on purpose: it is a bound, not a deployable method.

    With extra_points ({point: [x, y]}, a re-inspected panel) the caller is a live
    coordinator rather than the failed drone: it re-plans itself too and keeps flying.
    """
    import subprocess
    from geometry_msgs.msg import PoseStamped
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    from as2_python_api.kb_monitor.kb_event_handler import _QueryHelper

    me = ctx.drone_namespace
    failed = {b['drone'] for b in ctx.query(['?drone droneStatus ?s']) if b.get('s') == 'failed'}
    replan_self = extra_points is not None
    survivors = sorted(ns for ns in set(ctx.get_active_namespaces()) | ({me} if replan_self else set())
                       if (ns != me or replan_self) and ns not in failed)
    if not survivors:
        print(f'[kb_monitor] {me}: oracle — no survivors')
        _send_land_mission(ctx)
        return

    peers, poses, pubs, mids = {}, {}, {}, {}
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
        # The interpreter ignores a PAUSE whose mission_id is not the one it is
        # executing, so pause each survivor's current mission (after an earlier
        # auction it is no longer 0; with 0 the survivor kept flying its old route
        # and its old and new go_to's cancelled each other, skipping waypoints).
        h._node.create_subscription(
            String, f'/{ns}/mission_status',
            lambda m, _ns=ns: mids.__setitem__(_ns, json.loads(m.data).get('mission_id')), 10)
    time.sleep(0.5)  # publishers/subscriptions discover their peers
    deadline = time.time() + 2.0  # mission_status is published at 2 Hz
    while len(mids) < len(survivors) and time.time() < deadline:
        time.sleep(0.05)

    for ns in survivors:
        pause = MissionUpdate()
        pause.drone_id, pause.action = ns, MissionUpdate.PAUSE
        pause.mission_id = int(mids.get(ns) or 0)
        pubs[ns]['mission'].publish(pause)
    print(f'[kb_monitor] {me}: oracle — paused missions {mids}')
    deadline = time.time() + 3.0
    while len(poses) < len(survivors) and time.time() < deadline:
        time.sleep(0.05)
    time.sleep(0.5)  # let the paused drones settle, then take their poses
    starts = {ns: list(poses[ns]) for ns in survivors if ns in poses}

    points = {r['point']: [float(r['x']), float(r['y'])] for r in _uninspected(ctx.query, me)}
    points.update(extra_points or {})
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
    # Every write is checked by querying the survivor's KB back: removals and adds
    # travel on different topics, so on a loaded machine a late removal could wipe
    # freshly added assignments, leaving points nobody flies to (the run then hangs).
    def _count(ns, pattern):
        try:
            return len(peers[ns].query([pattern]))
        except Exception:
            return -1

    def _oracle_ranks(ns):
        prefix = f'{ORACLE_RANK_PREFIX}{seq % 10 ** 6:06d}'
        try:
            return sum(r['r'].strip('"').startswith(prefix)
                       for r in peers[ns].query(['?p pathRank ?r']))
        except Exception:
            return -1

    def _publish_until(ns, publish, done, what, timeout=6.0):
        deadline = time.time() + timeout
        while True:
            publish()
            t_retry = time.time() + 1.5
            while time.time() < min(t_retry, deadline):
                time.sleep(0.2)
                if done():
                    return True
            if time.time() >= deadline:
                print(f'[kb_monitor] {me}: oracle — {ns}: {what} not confirmed after {timeout:.0f} s')
                return False

    for ns in survivors:
        def _clear(ns=ns):
            # Only the assignments. Earlier ranks are not removed: knowledge_core
            # ignores the '?p pathRank ?r' wildcard (literal object), so waiting for
            # them to vanish never succeeded and the clear was re-published for the
            # whole timeout; the late copies then wiped part of the new assignments
            # (lost on the next route rebuild, e.g. a panel re-auction). The
            # routes follow this solve's ranks only (prefix + seq, see _oracle_ranks).
            rm = String()
            rm.data = '?p assignedTo ?d'
            pubs[ns]['remove'].publish(rm)
        _publish_until(ns, _clear,
                       lambda ns=ns: _count(ns, '?p assignedTo ?d') == 0, 'clear')
    for ns in survivors:
        facts = [f'{p} assignedTo {d}' for p, d in keep[ns]]
        for p, (x, y) in points.items():
            facts += [f'{p} xCoord "{x:.6f}"', f'{p} yCoord "{y:.6f}"',
                      f'{p} assignedTo {owner.get(p, ns)}']
        route = res['routes'].get(ns, [])
        for k, p in enumerate(route):
            facts.append(f'{p} pathRank "{ORACLE_RANK_PREFIX}{seq % 10 ** 6:06d}{k:06d}"')
        add = String()
        add.data = '\n'.join(facts)
        n_assigned = len(keep[ns]) + len(points)
        _publish_until(ns, lambda ns=ns, add=add: pubs[ns]['add'].publish(add),
                       lambda ns=ns, n=n_assigned, r=len(route):
                       _count(ns, '?p assignedTo ?d') == n and _oracle_ranks(ns) == r,
                       f'{n_assigned} assignments + {len(route)} ranks')
    ctx.add_fact(f'oracle solveTime "{res["solve_s"]:.3f}"')
    for ns in survivors:
        done = String()
        done.data = f'{ns} auctionStatus completed'
        pubs[ns]['add'].publish(done)
    time.sleep(0.5)
    for h in peers.values():
        h.destroy()
    if not replan_self:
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
    mid = _running_mid(ctx)

    # A failed drone neither coordinates nor bids: if it still owns the panel (it
    # inspected it before failing) it would win the re-auction and never fly it.
    # Its panels are then coordinated by the first surviving drone (by name).
    failed = {b['drone'] for b in ctx.query(['?drone droneStatus ?s'])
              if b.get('s', '').strip('"') == 'failed'}
    if ctx.drone_namespace in failed:
        print(f'[kb_monitor] {ctx.drone_namespace}: panel anomaly for {panel_id} — failed, no action')
        return
    # During an oracle recovery the assignments are cleared and rewritten on every
    # survivor's KB; an anomaly arriving then finds no owner anywhere, nobody
    # coordinates and the panel is never re-inspected. Wait for an owner to appear.
    owners = set()
    deadline = time.time() + 30.0
    while not owners and time.time() < deadline:
        owners = {r['d'] for r in ctx.query([f'{panel_id} assignedTo ?d'])}
        if not owners:
            time.sleep(0.5)
    if not owners:
        print(f'[kb_monitor] {ctx.drone_namespace}: {panel_id} has no owner after 30 s')
    failed |= {b['drone'] for b in ctx.query(['?drone droneStatus ?s'])
               if b.get('s', '').strip('"') == 'failed'}
    survivors = sorted(set(ctx.get_active_namespaces()) | {ctx.drone_namespace})
    survivors = [ns for ns in survivors if ns not in failed]
    if ctx.drone_namespace in owners:
        coordinator = ctx.drone_namespace
    elif owners and owners <= failed and survivors and survivors[0] == ctx.drone_namespace:
        coordinator = ctx.drone_namespace
        print(f'[kb_monitor] {ctx.drone_namespace}: {panel_id} owned by failed {sorted(owners)} '
              f'— coordinating its re-auction')
    else:
        coordinator = None
    panel_result = ctx.query([f'{panel_id} xCoord ?x', f'{panel_id} yCoord ?y']) if coordinator else []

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
    for fact in _rank_facts(ctx.query, panel_id):
        ctx.remove_fact(fact)

    # knowledge_core serves add_fact and remove_fact on separate subscriptions, one
    # message per loop, so on a loaded machine these removals can be applied after
    # the re-auction's own '<panel> assignedTo <winner>' write and wipe it: the
    # winner then builds its route without the panel and it is never re-inspected.
    # Launch the auction only once the KB confirms the removals.
    # (only the facts the auction rewrites: a goto still flying to the panel keeps
    # its 'to' record until it finishes, and on_auction_completed clears it then)
    stale = [f'{panel_id} assignedTo ?d', f'{panel_id} pathRank ?r']
    deadline = time.time() + 5.0
    while any(ctx.query([p]) for p in stale):
        if time.time() > deadline:
            print(f'[kb_monitor] {ctx.drone_namespace}: removals for {panel_id} not confirmed '
                  f'after 5 s — re-auctioning anyway')
            break
        time.sleep(0.1)

    all_ns = survivors

    if _opts().get('recovery_allocator') == 'oracle' and _opts().get('oracle_panel_replan'):
        print(f'[kb_monitor] {ctx.drone_namespace}: panel anomaly {panel_id} — oracle re-plan')
        # in a thread, like the Type I recovery, so this callback returns at once
        threading.Thread(target=_do_oracle_recovery, args=(ctx,),
                         kwargs={'extra_points': {panel_id: [panel_x, panel_y]}},
                         daemon=True).start()
        return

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
    exec_msg.mission_id = _new_mid(ctx, 2)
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

    # A failed drone runs its own recovery auction as [auction, land]: a new route
    # here would replace that land (cancelling it leaves the platform in EMERGENCY)
    # and fly the failed drone again. Same check as on_auction_started.
    if ctx.query([f'{ctx.drone_namespace} droneStatus ?status']):
        print(f'[kb_monitor] {ctx.drone_namespace}: failed — no new route, landing continues')
        return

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

    # The interpreter starts a new mission without stopping the one it is running.
    # on_auction_started paused it, but when two auctions overlap the PAUSE can land
    # while that mission is still being loaded and be ignored: both missions then
    # run and each go_to cancels the other's, so their items "succeed" unflown.
    # Stop the running mission explicitly first (a no-op if it is already paused).
    stop = MissionUpdate()
    stop.drone_id = ctx.drone_namespace
    stop.mission_id = _running_mid(ctx)
    stop.action = MissionUpdate.STOP
    ctx.publish_mission_update(stop)
    time.sleep(0.2)

    msg = MissionUpdate()
    msg.drone_id = ctx.drone_namespace
    msg.mission_id = _new_mid(ctx)
    msg.action = MissionUpdate.EXECUTE
    msg.mission = json.dumps(mission)
    ctx.publish_mission_update(msg)
    print(
        f'[kb_monitor] {ctx.drone_namespace}: sent {len(sorted_path)} go_to mission(s): {sorted_path}'
    )
