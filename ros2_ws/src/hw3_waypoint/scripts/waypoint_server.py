#!/usr/bin/env python3
"""Execute one (x, y, theta) waypoint from course-provided map-frame odometry."""

import math
import os
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from hw3_waypoint.action import DriveToPose


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value, bound):
    return max(-bound, min(bound, value))


def map_pose(odom):
    p = odom.pose.pose.position
    q = odom.pose.pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                     1 - 2 * (q.y * q.y + q.z * q.z))
    return p.x, p.y, wrap(yaw)


def front_clearance(scan):
    readings = []
    for index, distance in enumerate(scan.ranges):
        angle = wrap(scan.angle_min + index * scan.angle_increment)
        if abs(angle) <= 0.35 and math.isfinite(distance) and distance >= scan.range_min:
            readings.append(distance)
    return min(readings) if readings else math.inf


class WaypointServer(Node):
    def __init__(self):
        super().__init__('hw3_waypoint_server')
        callbacks = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        self.active = False
        self.odom = None
        self.scan = None
        self.odom_at = 0.0
        self.scan_at = 0.0
        # Staff-only data collection can exercise real wall-contact outcomes.
        # The distributed/default controller retains its 0.30 m stop margin.
        self.clearance_limit = (0.0 if os.environ.get('HW3_UNSAFE_DATA_COLLECTION') == '1'
                                else 0.30)
        # Tested course defaults; staff trials can override the speed ceilings.
        # The obstacle stop margin and success tolerances remain unchanged.
        self.linear_speed_limit = float(os.environ.get('HW3_LINEAR_SPEED_LIMIT', '0.54'))
        self.angular_speed_limit = float(os.environ.get('HW3_ANGULAR_SPEED_LIMIT', '1.2'))
        if not (0 < self.linear_speed_limit <= 0.90 and
                0 < self.angular_speed_limit <= 2.4):
            raise ValueError('Controller speed limits outside supported range')
        # Raising the speed ceiling must not amplify near-waypoint feedback.
        # Moderate gains retain gradual braking and avoid aggressive yaw corrections.
        self.linear_gain = 1.4
        self.angular_gain = 1.8
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data,
                                 callback_group=callbacks)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data,
                                 callback_group=callbacks)
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.server = ActionServer(self, DriveToPose, '/drive_to_pose',
                                   execute_callback=self.execute,
                                   cancel_callback=lambda _: CancelResponse.ACCEPT,
                                   callback_group=callbacks)
        self.get_logger().info(
            'Ready: /drive_to_pose accepts map-frame x/y (m), theta (rad); '
            f'linear_speed_limit={self.linear_speed_limit:.2f} m/s; '
            f'angular_speed_limit={self.angular_speed_limit:.2f} rad/s')

    def on_odom(self, msg):
        with self.lock:
            self.odom = msg
            self.odom_at = time.monotonic()

    def on_scan(self, msg):
        with self.lock:
            self.scan = msg
            self.scan_at = time.monotonic()

    def stop(self):
        self.cmd.publish(Twist())

    def result(self, code, message):
        result = DriveToPose.Result()
        result.success = code == 'OK'
        result.code = code
        result.message = message
        with self.lock:
            odom = self.odom
        if odom is not None:
            result.final_x, result.final_y, result.final_theta = map_pose(odom)
        return result

    def execute(self, handle):
        goal = handle.request
        if not all(math.isfinite(v) for v in (goal.x, goal.y, goal.theta)):
            handle.abort()
            return self.result('INVALID_GOAL', 'x, y, theta must be finite numbers')
        if not (-9.5 <= goal.x <= 9.5 and -5.8 <= goal.y <= 5.8):  # whole house
            handle.abort()
            return self.result('INVALID_GOAL', 'waypoint is outside the permitted map bounds')
        with self.lock:
            busy = self.active
            if not busy:
                self.active = True
        if busy:
            handle.abort()
            return self.result('BUSY', 'another waypoint is executing')
        started = time.monotonic()
        last_progress = started
        best_distance = math.inf
        position_reached = False
        try:
            while rclpy.ok():
                now = time.monotonic()
                if handle.is_cancel_requested:
                    self.stop()
                    handle.canceled()
                    return self.result('CANCELED', 'goal canceled by client')
                with self.lock:
                    odom, scan = self.odom, self.scan
                    odom_age, scan_age = now - self.odom_at, now - self.scan_at
                if self.count_publishers('/odom') != 1 or self.count_publishers('/scan') != 1:
                    self.stop()
                    handle.abort()
                    return self.result('AMBIGUOUS_SENSORS', 'expected one odometry and one lidar publisher')
                if odom is None or odom_age > 2.0:
                    self.stop()
                    handle.abort()
                    return self.result('ODOM_STALE', 'odometry missing or older than 2 seconds')
                if odom.header.frame_id != 'map':
                    self.stop()
                    handle.abort()
                    return self.result('ODOM_FRAME', 'odometry must be expressed in the map frame')
                if scan is None or scan_age > 2.0:
                    self.stop()
                    handle.abort()
                    return self.result('SCAN_STALE', 'lidar scan missing or older than 2 seconds')
                x, y, yaw = map_pose(odom)
                distance = math.hypot(goal.x - x, goal.y - y)
                final_error = wrap(goal.theta - yaw)
                if distance < 0.08 and abs(final_error) < 0.10:
                    self.stop()
                    handle.succeed()
                    return self.result('OK', 'waypoint reached within position/yaw tolerances')
                if now - started > 90.0:
                    self.stop()
                    handle.abort()
                    return self.result('TIMEOUT', 'waypoint not reached within 90 seconds')
                twist = Twist()
                # Leave position slack before rotating: switching on the
                # success boundary made millimetric pose jitter alternate
                # between opposite turn commands and forward corrections.
                if distance < 0.05:
                    position_reached = True
                elif distance >= 0.08 and abs(final_error) < 0.10:
                    # Finish the in-place turn before correcting any residual
                    # displacement; do not interrupt a turn with its opposite.
                    position_reached = False
                if not position_reached:
                    heading = math.atan2(goal.y - y, goal.x - x)
                    heading_error = wrap(heading - yaw)
                    if abs(heading_error) > 0.35:
                        phase = 'TURN_TO_TARGET'
                        twist.angular.z = clamp(self.angular_gain * heading_error,
                                                self.angular_speed_limit)
                        # Rotating in place cannot reduce distance to the
                        # waypoint. Do not label a long turn as a stall.
                        last_progress = now
                    else:
                        phase = 'DRIVE'
                        if front_clearance(scan) < self.clearance_limit:
                            self.stop()
                            handle.abort()
                            return self.result('BLOCKED',
                                               f'obstacle within {self.clearance_limit:.2f} m ahead; choose another waypoint')
                        twist.linear.x = min(self.linear_speed_limit,
                                             max(0.06, self.linear_gain * distance))
                        twist.angular.z = clamp(self.angular_gain * heading_error,
                                                self.angular_speed_limit)
                    if distance < best_distance - 0.02:
                        best_distance, last_progress = distance, now
                    if phase == 'DRIVE' and now - last_progress > 12.0:
                        self.stop()
                        handle.abort()
                        return self.result('STALLED', 'no distance progress for 12 seconds')
                else:
                    phase = 'ALIGN_FINAL_THETA'
                    heading_error = final_error
                    twist.angular.z = clamp(self.angular_gain * final_error,
                                            self.angular_speed_limit)
                self.cmd.publish(twist)
                feedback = DriveToPose.Feedback()
                feedback.phase = phase
                feedback.distance_remaining = distance
                feedback.heading_error = heading_error
                handle.publish_feedback(feedback)
                time.sleep(0.02)
            self.stop()
            handle.abort()
            return self.result('SHUTDOWN', 'ROS is shutting down')
        finally:
            self.stop()
            with self.lock:
                self.active = False


def main():
    rclpy.init()
    node = WaypointServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
