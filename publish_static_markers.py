#!/usr/bin/env python3
"""Publish solar panel and ground plane markers for bag replay visualization."""

import sys
import yaml
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter

sys.path.insert(0, str(__import__('pathlib').Path(__file__).parent))

from as2_interface.mission_manager import MissionInterpreter
from utils.waypoint_markers import publish_panel_markers, publish_ground_marker

MISSION = 'missions/FailRun/FailRun_count5.yaml'
GROUND_Z = 0.1

with open(MISSION) as f:
    payload = yaml.safe_load(f)

uav_names = [str(u) for u in payload['uavList']]
dummy_positions = {n: [0.0, 0.0, 0.0] for n in uav_names}
use_cartesian = bool(payload.get('use_cartesian_coordinates', False))
max_wp = payload.get('max_wp_distance')
filter_col = bool(payload.get('filter_collinear', False))

_, mission = MissionInterpreter.planner(
    0, payload, use_cartesian, dummy_positions, max_wp, filter_col
)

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

layers = [l for l in payload.get('layers', []) if l.get('name') == 'Area']
panel_orientation = float(layers[0]['orientation']) if layers else 90.0

xs = [v[0] for l in layers for v in l.get('values', [])]
ys = [v[1] for l in layers for v in l.get('values', [])]
arena_size_x = max(xs) - min(xs) + 4.0
arena_size_y = max(ys) - min(ys) + 4.0

rclpy.init()
node = Node(
    'static_marker_pub',
    parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)],
)
publish_ground_marker(node, arena_size_x, arena_size_y, subscriber_timeout=10.0)
publish_panel_markers(node, all_waypoints, orientation=panel_orientation, subscriber_timeout=10.0)
rclpy.shutdown()
