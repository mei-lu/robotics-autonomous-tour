#!/usr/bin/env python3
"""Minimal complete ROS 2 I/O example; it is intentionally not a maze solver.

The node reads camera, LiDAR, camera calibration, and map-frame odometry, then
sends one short relative waypoint through /drive_to_pose.  It demonstrates the
required interface without supplying perception, mapping, or navigation logic.
"""

import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, LaserScan

from hw3_waypoint.action import DriveToPose


def yaw_from_odom(message):
    q = message.pose.pose.orientation
    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                     1 - 2 * (q.y * q.y + q.z * q.z))


def front_clearance(scan):
    ranges = []
    for index, distance in enumerate(scan.ranges):
        angle = scan.angle_min + index * scan.angle_increment
        angle = math.atan2(math.sin(angle), math.cos(angle))
        if (abs(angle) <= 0.25 and math.isfinite(distance) and
                scan.range_min <= distance <= scan.range_max):
            ranges.append(distance)
    return min(ranges) if ranges else 0.0


def color_fractions(image):
    """Return rough green/red fractions from a sparse RGB/BGR sample."""
    encoding = image.encoding.lower()
    if encoding not in ("rgb8", "bgr8"):
        return 0.0, 0.0
    data = memoryview(image.data)
    green_count = red_count = total = 0
    for row in range(0, image.height, 16):
        base = row * image.step
        for col in range(0, image.width, 16):
            offset = base + 3 * col
            first, green, third = data[offset:offset + 3]
            red, blue = (first, third) if encoding == "rgb8" else (third, first)
            green_count += green > red + 30 and green > blue + 20
            red_count += red > green + 30 and red > blue + 20
            total += 1
    return green_count / total, red_count / total


class MinimalPolicy(Node):
    def __init__(self):
        super().__init__("minimal_policy_example")
        self.odom = self.scan = self.image = self.camera_info = None
        self.received = {"odom": 0.0, "scan": 0.0, "image": 0.0}
        self.sent = False
        self.done = False
        self.action = ActionClient(self, DriveToPose, "/drive_to_pose")
        self.create_subscription(Odometry, "/odom", self.on_odom,
                                 qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/scan", self.on_scan,
                                 qos_profile_sensor_data)
        self.create_subscription(Image, "/camera/image_raw", self.on_image,
                                 qos_profile_sensor_data)
        self.create_subscription(CameraInfo, "/camera/camera_info",
                                 self.on_camera_info, qos_profile_sensor_data)
        self.create_timer(0.1, self.tick)  # 10 Hz decision readiness check.

    def on_odom(self, message):
        self.odom = message
        self.received["odom"] = time.monotonic()

    def on_scan(self, message):
        self.scan = message
        self.received["scan"] = time.monotonic()

    def on_image(self, message):
        self.image = message
        self.received["image"] = time.monotonic()

    def on_camera_info(self, message):
        self.camera_info = message

    def ready(self):
        now = time.monotonic()
        return (all(value is not None for value in
                    (self.odom, self.scan, self.image, self.camera_info)) and
                self.odom.header.frame_id == "map" and
                all(now - stamp <= 2.0 for stamp in self.received.values()))

    def tick(self):
        if self.sent or not self.ready() or not self.action.server_is_ready():
            return
        clearance = front_clearance(self.scan)
        green, red = color_fractions(self.image)
        self.get_logger().info(
            f"observed front={clearance:.2f}m green={green:.3f} red={red:.3f} "
            f"camera_fx={self.camera_info.k[0]:.1f}")
        if clearance < 0.65:
            self.get_logger().error("No safe short demonstration waypoint")
            self.done = True
            return
        position = self.odom.pose.pose.position
        yaw = yaw_from_odom(self.odom)
        goal = DriveToPose.Goal()
        goal.x = position.x + 0.35 * math.cos(yaw)
        goal.y = position.y + 0.35 * math.sin(yaw)
        goal.theta = yaw
        self.sent = True
        self.get_logger().info(
            f"sending waypoint x={goal.x:.3f} y={goal.y:.3f} theta={goal.theta:.3f}")
        self.action.send_goal_async(goal).add_done_callback(self.on_goal)

    def on_goal(self, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().error("waypoint rejected")
            self.done = True
            return
        handle.get_result_async().add_done_callback(self.on_result)

    def on_result(self, future):
        response = future.result()
        result = response.result
        ok = (response.status == GoalStatus.STATUS_SUCCEEDED and
              result.success and result.code == "OK")
        self.get_logger().info(
            f"waypoint status={response.status} code={result.code} ok={ok}")
        self.done = True


def main():
    rclpy.init()
    node = MinimalPolicy()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

