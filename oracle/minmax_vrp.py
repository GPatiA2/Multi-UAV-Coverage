#!/usr/bin/env python3
"""minmax_vrp.py -- min-max open VRP oracle (OR-Tools), used for Type I recovery.

Given each surviving drone's position and the set of uninspected waypoints,
finds open routes (start at the drone, end anywhere) covering every waypoint
once, minimising the longest route:

    min  max_k L_k      s.t. each waypoint is visited by exactly one drone

Runs in its own interpreter with OR-Tools on PYTHONPATH (kept out of the ROS
Python, see ORACLE_PYTHONPATH in config/kb_handlers_reauction_colaware.py).
JSON on stdin, JSON on stdout:

    in : {"starts": {"drone1": [x, y], ...}, "points": {"wp_3": [x, y], ...},
          "time_limit": 5.0}
    out: {"routes": {"drone1": ["wp_3", ...], ...}, "max_route_m": 41.2,
          "solve_s": 5.01, "status": "ROUTING_SUCCESS"}
"""

__authors__ = 'Guillermo GP-Lenza'
__license__ = 'BSD-3-Clause'

import json
import math
import sys
import time

from ortools.constraint_solver import pywrapcp, routing_enums_pb2

SCALE = 100  # metres -> centimetres (OR-Tools works on integer arc costs)


def solve(starts: dict, points: dict, time_limit: float) -> dict:
    t0 = time.monotonic()
    drones = sorted(starts)
    names = sorted(points)
    if not names:
        return {'routes': {d: [] for d in drones}, 'max_route_m': 0.0,
                'solve_s': 0.0, 'status': 'EMPTY'}
    # Nodes: [drone starts..., waypoints..., one shared dummy end (free arcs)]
    coords = [starts[d] for d in drones] + [points[n] for n in names]
    n_start, n_wp = len(drones), len(names)
    end = n_start + n_wp
    n_nodes = end + 1

    def dist(i: int, j: int) -> int:
        if j == end or i == end:
            return 0  # open routes: finishing anywhere is free
        if j < n_start:
            return 10 ** 9  # never travel into another drone's start
        return int(round(SCALE * math.dist(coords[i], coords[j])))

    manager = pywrapcp.RoutingIndexManager(n_nodes, n_start, list(range(n_start)),
                                           [end] * n_start)
    routing = pywrapcp.RoutingModel(manager)
    cb = routing.RegisterTransitCallback(
        lambda a, b: dist(manager.IndexToNode(a), manager.IndexToNode(b)))
    routing.SetArcCostEvaluatorOfAllVehicles(cb)
    routing.AddDimension(cb, 0, 10 ** 9, True, 'Distance')
    # Min-max: penalise the longest route (global span) far above total length.
    routing.GetDimensionOrDie('Distance').SetGlobalSpanCostCoefficient(100)

    params = pywrapcp.DefaultRoutingSearchParameters()
    params.first_solution_strategy = routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC
    params.local_search_metaheuristic = (
        routing_enums_pb2.LocalSearchMetaheuristic.GUIDED_LOCAL_SEARCH)
    params.time_limit.FromMilliseconds(int(1000 * time_limit))
    sol = routing.SolveWithParameters(params)

    routes, longest = {}, 0.0
    for v, d in enumerate(drones):
        route, length = [], 0.0
        if sol is not None:
            idx = routing.Start(v)
            while not routing.IsEnd(idx):
                nxt = sol.Value(routing.NextVar(idx))
                node, nxt_node = manager.IndexToNode(idx), manager.IndexToNode(nxt)
                if n_start <= node < end:
                    route.append(names[node - n_start])
                if nxt_node != end:
                    length += dist(node, nxt_node) / SCALE
                idx = nxt
        routes[d] = route
        longest = max(longest, length)
    status = {0: 'ROUTING_NOT_SOLVED', 1: 'ROUTING_SUCCESS', 2: 'ROUTING_PARTIAL_SUCCESS',
              3: 'ROUTING_FAIL', 4: 'ROUTING_FAIL_TIMEOUT', 5: 'ROUTING_INVALID'}
    return {'routes': routes, 'max_route_m': longest,
            'solve_s': time.monotonic() - t0,
            'status': status.get(routing.status(), str(routing.status()))}


def main() -> None:
    req = json.load(sys.stdin)
    res = solve(req['starts'], req['points'], float(req.get('time_limit', 5.0)))
    json.dump(res, sys.stdout)


if __name__ == '__main__':
    main()
