#!/usr/bin/env python3
"""Publish ground plane and solar panel markers for visual inspection in RViz.

Uses the same planner call and parameter extraction as send_mission.py so the
visual output is guaranteed to match what appears during a real mission run.

Usage:
    python3 test_panel_markers.py missions/real_mission_run/real_mission_run.yaml
"""

import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import yaml
import rclpy
from rclpy.node import Node

from send_mission import plan_waypoints, extract_panel_params
from utils.waypoint_markers import publish_panel_markers, publish_ground_marker


def main() -> int:
    parser = argparse.ArgumentParser(description='Publish solar panel markers to RViz')
    parser.add_argument('mission', help='Path to the YAML mission file')
    args = parser.parse_args()

    with open(args.mission, 'r', encoding='utf-8') as f:
        payload = yaml.safe_load(f)

    uav_names = [str(u) for u in payload['uavList']]
    dummy_positions = {name: [0.0, 0.0, 0.0] for name in uav_names}

    waypoints = plan_waypoints(payload, dummy_positions)
    print(f'[test_panel_markers] {len(waypoints)} waypoints from planner')

    panel_orientation, arena_size_x, arena_size_y = extract_panel_params(payload)

    rclpy.init()
    node = Node('test_panel_markers')

    print('[test_panel_markers] publishing ground plane...')
    publish_ground_marker(node, arena_size_x, arena_size_y)
    print('[test_panel_markers] publishing solar panel markers...')
    publish_panel_markers(node, waypoints, orientation=panel_orientation)
    print('[test_panel_markers] done — spin to keep markers alive (Ctrl-C to exit)')

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

    return 0


if __name__ == '__main__':
    sys.exit(main())
