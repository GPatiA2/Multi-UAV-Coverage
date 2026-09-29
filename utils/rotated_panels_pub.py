#!/usr/bin/env python3
"""Subscribe to /solar_panels once, rotate every marker by 90 deg around Z,
and republish on the same topic under a different namespace.

Intended for rosbag replay with -C: the bag provides the original panel
orientation; this node adds a rotated copy so the camera overlay shows both.

Usage:
    python3 utils/rotated_panels_pub.py
    python3 utils/rotated_panels_pub.py --angle 90 --use-sim-time
"""

__authors__ = 'Guillermo GP-Lenza'
__license__ = 'BSD-3-Clause'

import argparse
import copy
import math
import sys

import rclpy
import rclpy.parameter
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from visualization_msgs.msg import MarkerArray


def _rotate_quat_z(q, angle_rad: float):
    """Pre-multiply q by a pure Z-rotation of angle_rad (world-frame yaw)."""
    half = angle_rad / 2.0
    rz, rw = math.sin(half), math.cos(half)
    # r = (0, 0, rz, rw);  result = r * q
    return (
        rw * q.x + rz * q.y,   # x
        rw * q.y - rz * q.x,   # y
        rw * q.z + rz * q.w,   # z
        rw * q.w - rz * q.z,   # w
    )


_TRANSIENT_LOCAL_QOS = QoSProfile(
    depth=10,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    reliability=ReliabilityPolicy.RELIABLE,
)


def _add_extra_cols(markers: list, n_cols: int) -> list:
    """Append n_cols extra columns to the right of the rightmost column."""
    if n_cols <= 0 or len(markers) < 2:
        return markers

    xs = sorted(set(round(m.pose.position.x, 4) for m in markers), reverse=True)
    if len(xs) < 2:
        return markers
    dx = xs[0] - xs[1]

    right_x = xs[0]
    right_markers = [m for m in markers if abs(m.pose.position.x - right_x) < 0.01]

    result = list(markers)
    next_id = max(m.id for m in markers) + 1
    for k in range(1, n_cols + 1):
        new_x = right_x + k * dx
        for ref in right_markers:
            new_m = copy.deepcopy(ref)
            new_m.id = next_id
            new_m.pose.position.x = new_x
            result.append(new_m)
            next_id += 1
    return result


def _interleave(markers: list, between: int) -> list:
    """Insert `between` evenly-spaced copies between each consecutive marker pair.

    Position is linearly interpolated in XY (z and orientation copied from the
    left neighbour, since all panels share the same yaw and ground level).
    """
    if between <= 0 or len(markers) < 2:
        return markers

    result = []
    next_id = max(m.id for m in markers) + 1

    for i, m in enumerate(markers):
        result.append(m)
        if i == len(markers) - 1:
            break
        n = markers[i + 1]
        dx = (n.pose.position.x - m.pose.position.x) / (between + 1)
        dy = (n.pose.position.y - m.pose.position.y) / (between + 1)
        for k in range(1, between + 1):
            fill = copy.deepcopy(m)
            fill.id = next_id
            fill.pose.position.x = m.pose.position.x + k * dx
            fill.pose.position.y = m.pose.position.y + k * dy
            result.append(fill)
            next_id += 1

    return result


_ORIG_COL_SEP = 1.0
_ORIG_ROW_SEP = 0.41675


class RotatedPanelsPub(Node):
    def __init__(self, in_topic: str, out_topic: str, angle_rad: float,
                 offset_x: float, offset_y: float, col_sep: float, row_sep: float,
                 out_ns: str, between: int, extra_cols: int, use_sim_time: bool):
        params = []
        if use_sim_time:
            params.append(rclpy.parameter.Parameter(
                'use_sim_time', rclpy.parameter.Parameter.Type.BOOL, True))
        super().__init__('rotated_panels_pub', parameter_overrides=params)

        self._angle_rad = angle_rad
        self._offset_x = offset_x
        self._offset_y = offset_y
        self._col_sep = col_sep
        self._row_sep = row_sep
        self._out_ns = out_ns
        self._between = between
        self._extra_cols = extra_cols
        self._done = False

        self._pub = self.create_publisher(MarkerArray, out_topic, _TRANSIENT_LOCAL_QOS)
        self._sub = self.create_subscription(
            MarkerArray, in_topic, self._cb, _TRANSIENT_LOCAL_QOS)
        self.get_logger().info(
            f'Waiting for markers on "{in_topic}" to publish rotated copy '
            f'(+{math.degrees(angle_rad):.0f} deg, {between} fill between each) '
            f'on "{out_topic}" ...'
        )

    def _cb(self, msg: MarkerArray) -> None:
        if self._done:
            return
        self._done = True

        cos_a = math.cos(self._angle_rad)
        sin_a = math.sin(self._angle_rad)

        source = _add_extra_cols(list(msg.markers), self._extra_cols)

        col_scale = self._col_sep / _ORIG_COL_SEP
        row_scale = self._row_sep / _ORIG_ROW_SEP

        rotated = []
        for m in source:
            r = copy.deepcopy(m)
            r.ns = self._out_ns
            # Scale spacing, then rotate+translate
            px = m.pose.position.x * col_scale
            py = m.pose.position.y * row_scale
            r.pose.position.x = cos_a * px - sin_a * py + self._offset_x
            r.pose.position.y = sin_a * px + cos_a * py + self._offset_y
            # Rotate orientation by the same angle
            x, y, z, w = _rotate_quat_z(m.pose.orientation, self._angle_rad)
            r.pose.orientation.x = x
            r.pose.orientation.y = y
            r.pose.orientation.z = z
            r.pose.orientation.w = w
            rotated.append(r)

        filled = _interleave(rotated, self._between)

        out = MarkerArray()
        out.markers = filled
        self._pub.publish(out)
        self.get_logger().info(
            f'Published {len(filled)} rotated panel markers '
            f'({len(rotated)} original + {len(filled) - len(rotated)} fill, '
            f'ns="{self._out_ns}")'
        )


def main() -> int:
    parser = argparse.ArgumentParser(
        description='Publish a rotated copy of /solar_panels markers')
    parser.add_argument('--in-topic', default='solar_panels',
                        help='Input MarkerArray topic to read from (default: solar_panels)')
    parser.add_argument('--topic', default='rotated_panels',
                        help='Output MarkerArray topic (default: rotated_panels)')
    parser.add_argument('--angle', type=float, default=90.0,
                        help='Extra yaw rotation in degrees (default: 90)')
    parser.add_argument('--ns', default='solar_panels_rot90',
                        help='Marker namespace for the rotated copy (default: solar_panels_rot90)')
    parser.add_argument('--offset-x', type=float, default=1.410,
                        help='X translation offset in metres after rotation (default: 0)')
    parser.add_argument('--offset-y', type=float, default=-1.150,
                        help='Y translation offset in metres after rotation (default: 0)')
    parser.add_argument('--between', type=int, default=0,
                        help='Extra panels to insert between each consecutive pair (default: 0)')
    parser.add_argument('--col-sep', type=float, default=0.8200,
                        help='Column spacing in metres for the rotated block (default: 1.0)')
    parser.add_argument('--row-sep', type=float, default=0.34500,
                        help='Row spacing in metres for the rotated block (default: 0.41675)')
    parser.add_argument('--extra-cols', type=int, default=2,
                        help='Extra columns to append to the right of the block before rotating (default: 2)')
    parser.add_argument('--use-sim-time', action='store_true',
                        help='Use simulation (bag) time')
    args = parser.parse_args()

    rclpy.init()
    node = RotatedPanelsPub(
        in_topic=args.in_topic,
        out_topic=args.topic,
        angle_rad=math.radians(args.angle),
        offset_x=args.offset_x,
        offset_y=args.offset_y,
        col_sep=args.col_sep,
        row_sep=args.row_sep,
        out_ns=args.ns,
        between=args.between,
        extra_cols=args.extra_cols,
        use_sim_time=args.use_sim_time,
    )

    # Spin until we have published once, then exit cleanly.
    while rclpy.ok() and not node._done:
        rclpy.spin_once(node, timeout_sec=0.1)

    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
