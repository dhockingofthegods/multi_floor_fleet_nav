#!/usr/bin/env python3
"""Convert narrow-cone ultrasonic LaserScan beams into sensor_msgs/Range messages."""

import math
from functools import partial

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Range


class UltrasonicRangeConverter(Node):
    """Subscribes to ultrasonic/scan_{0..N-1} and publishes ultrasonic/range_{0..N-1}."""

    def __init__(self) -> None:
        super().__init__('ultrasonic_range_converter')
        self.declare_parameter('num_sensors', 5)
        self.declare_parameter('field_of_view', 0.26)
        self.declare_parameter('min_range', 0.05)
        self.declare_parameter('max_range', 3.0)

        num_sensors = self.get_parameter('num_sensors').get_parameter_value().integer_value
        self._fov = float(self.get_parameter('field_of_view').value)
        self._min_range = float(self.get_parameter('min_range').value)
        self._max_range = float(self.get_parameter('max_range').value)

        self._pubs = {}
        self._subs = []
        for idx in range(num_sensors):
            pub = self.create_publisher(
                Range, f'ultrasonic/range_{idx}', qos_profile_sensor_data
            )
            self._pubs[idx] = pub
            sub = self.create_subscription(
                LaserScan,
                f'ultrasonic/scan_{idx}',
                partial(self._scan_callback, idx),
                qos_profile_sensor_data,
            )
            self._subs.append(sub)

    def _scan_callback(self, idx: int, msg: LaserScan) -> None:
        valid = [
            r for r in msg.ranges
            if math.isfinite(r) and self._min_range <= r <= self._max_range
        ]
        out = Range()
        out.header = msg.header
        out.radiation_type = Range.ULTRASOUND
        out.field_of_view = self._fov
        out.min_range = self._min_range
        out.max_range = self._max_range
        out.range = min(valid) if valid else float('inf')
        self._pubs[idx].publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = UltrasonicRangeConverter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
