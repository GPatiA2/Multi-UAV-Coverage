"""Pose-based waypoint completion tracking shared between send_mission.py and failure_injector.py.

Both scripts must use this module so they measure mission completion identically.

Two input formats are supported:
  - Planner output (processed per-drone plan): {drone_name: [{name, values}, ...]}
    Use collect_waypoints().
  - Raw spec YAML (as written by the user): {status, uavList, layers, ...}
    Use collect_waypoints_from_raw_spec(), which runs MissionInterpreter.planner()
    internally to expand the area geometry into actual sweep waypoints.
"""

__authors__ = 'Guillermo GP-Lenza'
__license__ = 'BSD-3-Clause'

# Must match across both scripts — change here, takes effect everywhere.
GROUND_Z: float = 0.1    # waypoints at or below this z are transit/land points, not coverage
REACH_DIST: float = 0.5  # metres — a drone is considered to have visited a waypoint when its
                          # 2-D (x, y) distance to it drops below this threshold


def collect_waypoints(mission: dict) -> list:
    """Extract unique above-ground coverage waypoints from a parsed mission YAML.

    For Area legs the first and last points are drone transit positions
    (takeoff origin and next-leg destination), not coverage points, so they
    are excluded.

    Returns a list of [x, y, z] floats.
    """
    waypoints: list = []
    seen: set = set()
    for _uav, legs in mission.items():
        for leg in legs:
            if leg['name'] == 'LandPoint':
                continue
            points = leg['values']
            if leg['name'] == 'Area' and len(points) > 2:
                points = points[1:-1]
            for pt in points:
                if float(pt[2]) <= GROUND_Z:
                    continue
                key = (round(float(pt[0]), 3), round(float(pt[1]), 3), round(float(pt[2]), 3))
                if key not in seen:
                    seen.add(key)
                    waypoints.append([float(pt[0]), float(pt[1]), float(pt[2])])
    return waypoints


def collect_waypoints_from_raw_spec(spec: dict) -> list:
    """Extract coverage waypoints from a raw spec YAML (has a top-level `layers` key).

    Runs MissionInterpreter.planner() with dummy initial positions to expand the
    area geometry into the actual back-and-forth sweep waypoints, then delegates
    to collect_waypoints() for deduplication.  Dummy positions are safe because
    initial_positions only affects per-drone assignment, not the coverage grid.
    """
    from as2_interface.mission_manager import MissionInterpreter

    use_cartesian = bool(spec.get('use_cartesian_coordinates', False))
    max_wp_distance = spec.get('max_wp_distance')
    if max_wp_distance is not None:
        max_wp_distance = float(max_wp_distance)
    filter_collinear = bool(spec.get('filter_collinear', False))
    uav_names = [str(u) for u in spec['uavList']]
    initial_positions = {name: [0.0, 0.0, 0.0] for name in uav_names}

    _, mission = MissionInterpreter.planner(
        0, spec, use_cartesian, initial_positions, max_wp_distance, filter_collinear
    )
    return collect_waypoints(mission)


class WaypointProgressTracker:
    """Tracks physical waypoint visits using 2-D pose proximity.

    Algorithm: on each pose update, find the nearest unvisited waypoint within
    REACH_DIST metres (2-D Euclidean, z ignored).  If one is found, mark it
    visited.  This mirrors exactly what send_mission.WaypointMarkerTracker does
    for its done-event check.

    No ROS2 dependency — construct with a plain Python list of waypoints.
    """

    def __init__(self, waypoints: list) -> None:
        # Store only x, y — matching the 2-D distance check below.
        self._wps: list = [[float(w[0]), float(w[1])] for w in waypoints]
        self._visited: set = set()
        self._reach2: float = REACH_DIST ** 2

    def mark_near(self, x: float, y: float) -> bool:
        """Mark the nearest unvisited waypoint within REACH_DIST as visited.

        Returns True if a waypoint was newly marked.
        """
        best_i, best_d2 = None, self._reach2
        for i, (wx, wy) in enumerate(self._wps):
            if i in self._visited:
                continue
            d2 = (x - wx) ** 2 + (y - wy) ** 2
            if d2 < best_d2:
                best_d2, best_i = d2, i
        if best_i is not None:
            self._visited.add(best_i)
            return True
        return False

    def visited_points(self) -> list:
        """[x, y] of every waypoint visited so far."""
        return [list(self._wps[i]) for i in sorted(self._visited)]

    def progress(self) -> tuple:
        """Return (n_visited, n_total)."""
        return len(self._visited), len(self._wps)

    def all_visited(self) -> bool:
        n = len(self._wps)
        return n > 0 and len(self._visited) >= n
