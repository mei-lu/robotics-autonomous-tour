#!/usr/bin/env python3
"""Live transport check in Docker or a native Ubuntu course session."""

import json
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan


def main():
    rclpy.init()
    node = Node('hw3_interface_probe')
    seen = {}

    def record(topic, details):
        def callback(message):
            seen[topic] = details(message)
        return callback

    subscriptions = [
        node.create_subscription(
            Odometry, '/odom', record('/odom', lambda m: {
                'frame': m.header.frame_id,
                'child_frame': m.child_frame_id,
                'x': round(m.pose.pose.position.x, 3),
                'y': round(m.pose.pose.position.y, 3),
            }), qos_profile_sensor_data),
        node.create_subscription(
            LaserScan, '/scan', record('/scan', lambda m: {
                'frame': m.header.frame_id, 'samples': len(m.ranges),
                'range_min': m.range_min, 'range_max': m.range_max,
            }), qos_profile_sensor_data),
        node.create_subscription(
            Image, '/camera/image_raw', record('/camera/image_raw', lambda m: {
                'frame': m.header.frame_id, 'width': m.width, 'height': m.height,
                'encoding': m.encoding, 'bytes': len(m.data),
            }), qos_profile_sensor_data),
    ]
    deadline = time.monotonic() + 15
    while time.monotonic() < deadline and len(seen) < 3:
        rclpy.spin_once(node, timeout_sec=0.2)
    for topic in ('/odom', '/scan', '/camera/image_raw'):
        if topic in seen:
            seen[topic]['publishers'] = node.count_publishers(topic)
    seen['/cmd_vel'] = {'bridge_subscribers': node.count_subscribers('/cmd_vel')}
    print(json.dumps(seen, indent=2, sort_keys=True))
    ok = (all(topic in seen for topic in ('/odom', '/scan', '/camera/image_raw'))
          and seen['/odom']['frame'] == 'map'
          and seen['/scan']['samples'] > 0
          and seen['/camera/image_raw']['width'] > 0
          and seen['/camera/image_raw']['bytes'] > 0
          and all(seen[topic]['publishers'] == 1 for topic in
                  ('/odom', '/scan', '/camera/image_raw'))
          and seen['/cmd_vel']['bridge_subscribers'] > 0)
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(0 if ok else 1)


if __name__ == '__main__':
    main()
