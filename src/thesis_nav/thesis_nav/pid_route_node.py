#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String, Bool


def clamp(value, min_value, max_value):
    return max(min(value, max_value), min_value)


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class PIDRouteNode(Node):
    def __init__(self):
        super().__init__('pid_route_node')

        scan_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status_pub = self.create_publisher(String, '/pid_route_status', 10)

        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )

        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            scan_qos
        )

        self.goal_sub = self.create_subscription(
            String,
            '/pid_route_goal',
            self.goal_callback,
            10
        )

        self.stop_sub = self.create_subscription(
            Bool,
            '/pid_stop',
            self.stop_callback,
            10
        )

        # Current odom pose
        self.x = None
        self.y = None
        self.yaw = None

        # LiDAR
        self.front_min = float('inf')
        self.front_stop_distance = 0.50

        # Movement speeds
        self.move_speed = 0.70
        self.turn_speed = 0.70

        # Tolerances
        self.distance_tolerance = 0.08
        self.angle_tolerance = math.radians(8.0)

        # Route state
        self.active_route_name = None
        self.route_steps = []
        self.step_index = 0
        self.current_step_started = False

        self.start_x = 0.0
        self.start_y = 0.0
        self.start_yaw = 0.0
        self.target_yaw = 0.0
        self.stop_until_time = None

        self.last_status_time = 0.0

        # EDIT DISTANCES HERE
        # Use forward/backward first. Avoid left/right turns unless rotation is physically correct.
        self.routes = {
            "test_forward": [
                ("forward", 0.50),
                ("stop", 0.5),
            ],

            "hallway_1": [
                ("forward", 0.80),
                ("stop", 0.5),
            ],

            "station_1_biodegradable": [
                ("forward", 1.20),
                ("stop", 0.5),
            ],

            "station_1_recyclable": [
                ("forward", 1.50),
                ("stop", 0.5),
            ],

            "disposal_area": [
                ("backward", 0.80),
                ("stop", 0.5),
            ],

            "dock": [
                ("backward", 1.00),
                ("stop", 0.5),
            ],

            # Only use these if rotation command physically rotates correctly.
            "test_turn_right": [
                ("right", 90.0),
                ("stop", 0.5),
            ],

            "test_turn_left": [
                ("left", 90.0),
                ("stop", 0.5),
            ],
        }

        self.timer = self.create_timer(0.05, self.control_loop)

        self.publish_status("DISTANCE route PID started.")
        self.publish_status("Listening: /odom, /scan, /pid_route_goal, /pid_stop")
        self.publish_status("Send route name to /pid_route_goal.")

    def publish_status(self, text):
        msg = String()
        msg.data = text
        self.status_pub.publish(msg)
        self.get_logger().info(text)

    def publish_status_limited(self, text, interval=1.0):
        now = time.time()
        if now - self.last_status_time >= interval:
            self.publish_status(text)
            self.last_status_time = now

    def odom_callback(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.yaw = yaw_from_quaternion(msg.pose.pose.orientation)

    def scan_callback(self, msg):
        front_ranges = []

        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r <= 0.05:
                continue

            angle = msg.angle_min + i * msg.angle_increment
            angle_deg = math.degrees(angle)

            # Check both possible front directions because your LiDAR orientation was confusing before.
            normal_front = -40.0 <= angle_deg <= 40.0
            flipped_front = angle_deg >= 140.0 or angle_deg <= -140.0

            if normal_front or flipped_front:
                front_ranges.append(r)

        self.front_min = min(front_ranges) if front_ranges else float('inf')

    def goal_callback(self, msg):
        route_name = msg.data.strip()

        if route_name not in self.routes:
            self.publish_status(f"Unknown route: {route_name}")
            self.publish_status(f"Available routes: {list(self.routes.keys())}")
            return

        self.active_route_name = route_name
        self.route_steps = self.routes[route_name]
        self.step_index = 0
        self.current_step_started = False
        self.stop_until_time = None

        self.publish_status(f"Starting distance route: {route_name}")

    def stop_callback(self, msg):
        if msg.data:
            self.active_route_name = None
            self.route_steps = []
            self.step_index = 0
            self.current_step_started = False
            self.stop_robot()
            self.publish_status("PID STOP received. Route cancelled.")

    def stop_robot(self):
        self.cmd_pub.publish(Twist())

    def start_step(self, action, value):
        self.start_x = self.x
        self.start_y = self.y
        self.start_yaw = self.yaw

        if action == "left":
            self.target_yaw = normalize_angle(self.start_yaw + math.radians(value))
        elif action == "right":
            self.target_yaw = normalize_angle(self.start_yaw - math.radians(value))

        if action == "stop":
            self.stop_until_time = time.time() + float(value)
        else:
            self.stop_until_time = None

        self.current_step_started = True
        self.publish_status(
            f"Step {self.step_index + 1}/{len(self.route_steps)}: {action} {value}"
        )

    def finish_step(self):
        self.stop_robot()
        self.step_index += 1
        self.current_step_started = False
        self.stop_until_time = None

    def distance_from_step_start(self):
        return math.hypot(self.x - self.start_x, self.y - self.start_y)

    def control_loop(self):
        cmd = Twist()

        if self.x is None or self.y is None or self.yaw is None:
            self.publish_status_limited("Waiting for /odom...")
            self.stop_robot()
            return

        if self.active_route_name is None:
            self.stop_robot()
            return

        if self.step_index >= len(self.route_steps):
            self.publish_status(f"Route completed: {self.active_route_name}")
            self.active_route_name = None
            self.stop_robot()
            return

        action, value = self.route_steps[self.step_index]

        if not self.current_step_started:
            self.start_step(action, value)

        # Obstacle stop only for forward motion
        if action == "forward" and self.front_min < self.front_stop_distance:
            self.publish_status_limited(
                f"OBSTACLE DETECTED front={self.front_min:.2f}m. Stopping until clear."
            )
            self.stop_robot()
            return

        if action == "stop":
            self.stop_robot()
            if time.time() >= self.stop_until_time:
                self.finish_step()
            return

        if action == "forward":
            travelled = self.distance_from_step_start()

            if travelled >= float(value) - self.distance_tolerance:
                self.finish_step()
            else:
                cmd.linear.x = self.move_speed
                self.publish_status_limited(
                    f"Forward: travelled={travelled:.2f}/{value:.2f}m"
                )

        elif action == "backward":
            travelled = self.distance_from_step_start()

            if travelled >= float(value) - self.distance_tolerance:
                self.finish_step()
            else:
                cmd.linear.x = -self.move_speed
                self.publish_status_limited(
                    f"Backward: travelled={travelled:.2f}/{value:.2f}m"
                )

        elif action == "side_left":
            travelled = self.distance_from_step_start()

            if travelled >= float(value) - self.distance_tolerance:
                self.finish_step()
            else:
                cmd.linear.y = self.move_speed
                self.publish_status_limited(
                    f"Side left: travelled={travelled:.2f}/{value:.2f}m"
                )

        elif action == "side_right":
            travelled = self.distance_from_step_start()

            if travelled >= float(value) - self.distance_tolerance:
                self.finish_step()
            else:
                cmd.linear.y = -self.move_speed
                self.publish_status_limited(
                    f"Side right: travelled={travelled:.2f}/{value:.2f}m"
                )

        elif action in ["left", "right"]:
            heading_error = normalize_angle(self.target_yaw - self.yaw)

            if abs(heading_error) <= self.angle_tolerance:
                self.finish_step()
            else:
                sign = 1.0 if heading_error >= 0.0 else -1.0
                cmd.angular.z = sign * self.turn_speed
                self.publish_status_limited(
                    f"Turning {action}: error={math.degrees(heading_error):.1f}deg"
                )

        else:
            self.publish_status(f"Unknown action in route: {action}")
            self.finish_step()

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = PIDRouteNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.active_route_name = None
        node.stop_robot()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
