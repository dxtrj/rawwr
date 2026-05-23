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
# NAVIGATION SETTINGS
# =========================
GOAL_TOLERANCE = 0.30

FORWARD_SPEED = 1.0
TURN_SPEED = 1.0
ANGLE_TOLERANCE = 0.45

SLOWDOWN_DISTANCE = 1.2
MIN_FORWARD_SPEED = 0.75

# =========================
# LIDAR OBSTACLE SETTINGS
# =========================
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


class CoordinateNavigationNode(Node):
    def __init__(self):
        super().__init__("coordinate_navigation_node")

        self.stations = self.load_stations()

        self.target_name = None
        self.target_x = None
        self.target_y = None
        self.active = False

        self.front_clear = True
        self.min_front_distance = None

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

        self.timer = self.create_timer(0.1, self.control_loop)

        self.get_logger().info("Coordinate navigation node started.")
        self.get_logger().info("Mode: rotate first, then move forward.")
        self.get_logger().info(f"Loaded points: {list(self.stations.keys())}")
        self.get_logger().info("Waiting for /target_station...")

    def load_stations(self):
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

        if name not in self.stations:
            self.get_logger().error(f"Unknown target: {name}")
            self.get_logger().info(f"Available targets: {list(self.stations.keys())}")
            self.stop_robot()
            self.active = False
            return

        point = self.stations[name]

        self.target_name = name
        self.target_x = float(point["x"])
        self.target_y = float(point["y"])
        self.active = True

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

        if len(close_readings) >= 3:
            self.front_clear = False
        else:
            self.front_clear = True

    def get_robot_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                "map",
                "base_link",
                Time()
            )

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

    def control_loop(self):
        if not self.active:
            self.stop_robot()
            return

        pose = self.get_robot_pose()

        if pose is None:
            self.stop_robot()
            return

        x, y, yaw = pose

        dx = self.target_x - x
        dy = self.target_y - y

        distance = math.sqrt(dx * dx + dy * dy)

        target_angle = math.atan2(dy, dx)
        angle_error = normalize_angle(target_angle - yaw)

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

        # Step 1: rotate toward waypoint
        if abs(angle_error) > ANGLE_TOLERANCE:
            cmd.linear.x = 0.0
            cmd.linear.y = 0.0

            if angle_error > 0:
                cmd.angular.z = TURN_SPEED
            else:
                cmd.angular.z = -TURN_SPEED

            self.cmd_pub.publish(cmd)
            return

        # Step 2: stop if obstacle in front
        if not self.front_clear:
            if self.min_front_distance is not None:
                self.get_logger().warn(
                    f"Obstacle in front: {self.min_front_distance:.2f} m. Stopping.",
                    throttle_duration_sec=1.0
                )
            else:
                self.get_logger().warn(
                    "Obstacle in front. Stopping.",
                    throttle_duration_sec=1.0
                )

            self.stop_robot()
            return

        # Step 3: move forward
        speed = FORWARD_SPEED

        if distance < SLOWDOWN_DISTANCE:
            speed = FORWARD_SPEED * (distance / SLOWDOWN_DISTANCE)
            speed = clamp(speed, MIN_FORWARD_SPEED, FORWARD_SPEED)

        cmd.linear.x = speed
        cmd.linear.y = 0.0

        # Small correction while moving
        correction = 0.35 * angle_error
        correction = clamp(correction, -0.25, 0.25)
        cmd.angular.z = correction

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)

    node = CoordinateNavigationNode()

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
