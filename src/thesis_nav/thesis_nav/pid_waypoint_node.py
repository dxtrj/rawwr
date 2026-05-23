#!/usr/bin/env python3

import math
import os
import yaml

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

import tf2_ros


STATIONS_FILE = "/home/thesis/thesis_ws/config/stations.yaml"

# =========================
# PID / CONTROL SETTINGS
# =========================
GOAL_TOLERANCE = 0.30          # meters

MAX_LINEAR = 1.0               # robot needs high command to move
MIN_LINEAR = 0.75

MAX_ANGULAR = 1.0
MIN_ANGULAR = 0.55

TURN_ONLY_ANGLE = 0.45         # radians; rotate first if angle error is large
SLOWDOWN_DISTANCE = 1.0

KP_DIST = 1.0
KP_ANGLE = 1.4
KD_ANGLE = 0.15

# =========================
# LIDAR OBSTACLE SETTINGS
# =========================
USE_LIDAR_STOP = True
FRONT_STOP_DISTANCE = 0.30
FRONT_ANGLE_WIDTH = 0.20


def normalize_angle(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def clamp(value, low, high):
    return max(low, min(value, high))


def with_min_speed(value, min_value, max_value):
    if abs(value) < 0.001:
        return 0.0

    sign = 1.0 if value > 0 else -1.0
    mag = clamp(abs(value), min_value, max_value)
    return sign * mag


class PIDWaypointNode(Node):
    def __init__(self):
        super().__init__("pid_waypoint_node")

        self.points = self.load_points()

        self.target_name = None
        self.target_x = None
        self.target_y = None
        self.active = False

        self.front_clear = True
        self.min_front_distance = None

        self.prev_angle_error = 0.0
        self.prev_time = None

        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.result_pub = self.create_publisher(String, "/navigation_result", 10)

        self.target_sub = self.create_subscription(
            String,
            "/target_station",
            self.target_callback,
            10
        )

        self.scan_sub = self.create_subscription(
            LaserScan,
            "/scan",
            self.scan_callback,
            qos_profile_sensor_data
        )

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.timer = self.create_timer(0.10, self.control_loop)

        self.get_logger().info("PID waypoint node started.")
        self.get_logger().info(f"Loaded points: {list(self.points.keys())}")
        self.get_logger().info("Waiting for /target_station...")

    def load_points(self):
        if not os.path.exists(STATIONS_FILE):
            raise FileNotFoundError(f"Missing stations file: {STATIONS_FILE}")

        with open(STATIONS_FILE, "r") as f:
            data = yaml.safe_load(f)

        if data is None:
            return {}

        if "stations" in data:
            data = data["stations"]

        return data

    def target_callback(self, msg):
        name = msg.data.strip()

        if name not in self.points:
            self.get_logger().error(f"Unknown target: {name}")
            self.get_logger().info(f"Available: {list(self.points.keys())}")
            self.stop_robot()
            self.active = False
            return

        p = self.points[name]
        self.target_name = name
        self.target_x = float(p["x"])
        self.target_y = float(p["y"])
        self.active = True

        self.prev_angle_error = 0.0
        self.prev_time = None

        self.get_logger().info(
            f"New target: {self.target_name} "
            f"x={self.target_x:.3f}, y={self.target_y:.3f}"
        )

    def scan_callback(self, msg):
        front_ranges = []

        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r):
                continue

            if r <= max(msg.range_min, 0.08):
                continue

            if r >= msg.range_max:
                continue

            angle = msg.angle_min + i * msg.angle_increment

            if abs(angle) < FRONT_ANGLE_WIDTH:
                front_ranges.append(r)

        if not front_ranges:
            self.front_clear = True
            self.min_front_distance = None
            return

        self.min_front_distance = min(front_ranges)
        close_readings = [r for r in front_ranges if r < FRONT_STOP_DISTANCE]

        self.front_clear = len(close_readings) < 3

    def get_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_link", Time())

            x = tf.transform.translation.x
            y = tf.transform.translation.y
            yaw = yaw_from_quaternion(tf.transform.rotation)

            return x, y, yaw

        except Exception as e:
            self.get_logger().warn(
                f"Waiting for TF map -> base_link: {e}",
                throttle_duration_sec=2.0
            )
            return None

    def stop_robot(self):
        self.cmd_pub.publish(Twist())

    def publish_result(self, text):
        msg = String()
        msg.data = text
        self.result_pub.publish(msg)

    def clear_target(self):
        self.active = False
        self.target_name = None
        self.target_x = None
        self.target_y = None
        self.prev_angle_error = 0.0
        self.prev_time = None

    def control_loop(self):
        if not self.active:
            self.stop_robot()
            return

        pose = self.get_pose()
        if pose is None:
            self.stop_robot()
            return

        x, y, yaw = pose

        dx = self.target_x - x
        dy = self.target_y - y

        distance = math.sqrt(dx * dx + dy * dy)
        target_angle = math.atan2(dy, dx)
        angle_error = normalize_angle(target_angle - yaw)

        now = self.get_clock().now().nanoseconds / 1e9

        if self.prev_time is None:
            dt = 0.10
        else:
            dt = max(0.001, now - self.prev_time)

        d_angle = normalize_angle(angle_error - self.prev_angle_error) / dt

        self.prev_angle_error = angle_error
        self.prev_time = now

        self.get_logger().info(
            f"Target={self.target_name} "
            f"dist={distance:.2f}m "
            f"angle_error={math.degrees(angle_error):.1f}deg "
            f"front_clear={self.front_clear}",
            throttle_duration_sec=1.0
        )

        if distance <= GOAL_TOLERANCE:
            self.get_logger().info(f"Reached target: {self.target_name}")
            self.stop_robot()
            self.publish_result("reached")
            self.clear_target()
            return

        cmd = Twist()

        # 1. Rotate first if target is not in front
        if abs(angle_error) > TURN_ONLY_ANGLE:
            angular_cmd = KP_ANGLE * angle_error + KD_ANGLE * d_angle
            angular_cmd = clamp(angular_cmd, -MAX_ANGULAR, MAX_ANGULAR)
            angular_cmd = with_min_speed(angular_cmd, MIN_ANGULAR, MAX_ANGULAR)

            cmd.linear.x = 0.0
            cmd.linear.y = 0.0
            cmd.angular.z = angular_cmd

            self.cmd_pub.publish(cmd)
            return

        # 2. Stop if obstacle in front
        if USE_LIDAR_STOP and not self.front_clear:
            if self.min_front_distance is not None:
                self.get_logger().warn(
                    f"Obstacle in front: {self.min_front_distance:.2f} m. Stopping.",
                    throttle_duration_sec=1.0
                )
            self.stop_robot()
            return

        # 3. Move forward with small heading correction
        linear_cmd = KP_DIST * distance

        if distance < SLOWDOWN_DISTANCE:
            linear_cmd = MAX_LINEAR * (distance / SLOWDOWN_DISTANCE)

        linear_cmd = clamp(linear_cmd, MIN_LINEAR, MAX_LINEAR)

        angular_cmd = 0.45 * angle_error
        angular_cmd = clamp(angular_cmd, -0.30, 0.30)

        cmd.linear.x = linear_cmd
        cmd.linear.y = 0.0
        cmd.angular.z = angular_cmd

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = PIDWaypointNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.stop_robot()
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
