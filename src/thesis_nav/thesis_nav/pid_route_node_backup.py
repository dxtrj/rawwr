#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


def clamp(value, min_value, max_value):
    return max(min(value, max_value), min_value)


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

        # Current robot pose from /odom
        self.x = None
        self.y = None
        self.yaw = None

        # LiDAR zone distances
        self.front_min = float('inf')
        self.left_min = float('inf')
        self.right_min = float('inf')
        self.rear_min = float('inf')

        # Safety thresholds
        self.front_stop_distance = 0.40
        self.side_stop_distance = 0.30
        self.rear_stop_distance = 0.30

        # PID parameters
        self.kp_distance = 0.70
        self.kp_heading = 1.20
        self.kp_turn = 1.80

        self.max_linear_speed = 0.80
        self.min_linear_speed = 0.70
        self.max_angular_speed = 0.75
        self.min_angular_speed = 0.60

        self.distance_tolerance = 0.04
        self.angle_tolerance = math.radians(4.0)

        # Route state
        self.active_route_name = None
        self.route_steps = []
        self.step_index = 0
        self.current_step_started = False

        self.start_x = 0.0
        self.start_y = 0.0
        self.start_yaw = 0.0
        self.target_yaw = 0.0

        self.last_status_time = 0.0

        # Routes: edit these distances based on your actual hallway/frame
        self.routes = {
            "test_forward": [
                ("forward", 0.50),
            ],

            "test_turn_right": [
                ("right", 80.0),
            ],

            "test_square": [
                ("forward", 0.40),
                ("right", 90.0),
                ("forward", 0.40),
                ("right", 90.0),
                ("forward", 0.40),
                ("right", 90.0),
                ("forward", 0.40),
                ("right", 90.0),
            ],

            "station_1_biodegradable": [
                ("forward", 1.00),
                ("right", 90.0),
                ("forward", 0.60),
                ("stop", 1.0),
            ],

            "station_1_recyclable": [
                ("forward", 1.20),
                ("right", 90.0),
                ("forward", 0.80),
                ("stop", 1.0),
            ],

            "disposal_area": [
                ("backward", 0.40),
                ("left", 90.0),
                ("forward", 1.00),
                ("stop", 1.0),
            ],

            "dock": [
                ("backward", 0.60),
                ("right", 70.0),
                ("forward", 0.70),
                ("stop", 1.0),
            ],
        }

        self.timer = self.create_timer(0.05, self.control_loop)

        self.publish_status("PID route node started. Publish route name to /pid_route_goal.")
        self.get_logger().info("PID route node ready.")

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
        front = []
        left = []
        right = []
        rear = []

        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r):
                continue

            # Ignore very close readings that are probably robot frame reflections
            if r < 0.08:
                continue

            angle_rad = msg.angle_min + i * msg.angle_increment
            angle_deg = math.degrees(angle_rad)

            # Normalize to -180 to +180
            if angle_deg > 180.0:
                angle_deg -= 360.0
            if angle_deg < -180.0:
                angle_deg += 360.0

            # Adjust these zones if your LiDAR front is not 0 degrees
            if -45.0 <= angle_deg <= 45.0:
                front.append(r)
            elif 60.0 <= angle_deg <= 120.0:
                left.append(r)
            elif -120.0 <= angle_deg <= -60.0:
                right.append(r)
            elif angle_deg >= 150.0 or angle_deg <= -150.0:
                rear.append(r)

        self.front_min = min(front) if front else float('inf')
        self.left_min = min(left) if left else float('inf')
        self.right_min = min(right) if right else float('inf')
        self.rear_min = min(rear) if rear else float('inf')

    def goal_callback(self, msg):
        route_name = msg.data.strip()

        if route_name == "stop":
            self.stop_route()
            self.publish_status("Emergency stop received.")
            return

        if route_name not in self.routes:
            self.publish_status(f"Unknown route: {route_name}")
            return

        if self.x is None or self.y is None or self.yaw is None:
            self.publish_status("Cannot start route: no /odom yet.")
            return

        self.active_route_name = route_name
        self.route_steps = self.routes[route_name]
        self.step_index = 0
        self.current_step_started = False

        self.publish_status(f"Started route: {route_name}")

    def stop_robot(self):
        cmd = Twist()
        self.cmd_pub.publish(cmd)

    def stop_route(self):
        self.active_route_name = None
        self.route_steps = []
        self.step_index = 0
        self.current_step_started = False
        self.stop_robot()

    def start_current_step(self):
        action, value = self.route_steps[self.step_index]

        self.start_x = self.x
        self.start_y = self.y
        self.start_yaw = self.yaw

        if action == "left":
            self.target_yaw = normalize_angle(self.start_yaw + math.radians(value))
        elif action == "right":
            self.target_yaw = normalize_angle(self.start_yaw - math.radians(value))
        else:
            self.target_yaw = self.start_yaw

        self.current_step_started = True
        self.step_start_time = time.time()

        self.publish_status(
            f"Step {self.step_index + 1}/{len(self.route_steps)}: {action} {value}"
        )

    def finish_current_step(self):
        self.stop_robot()
        time.sleep(0.05)

        self.step_index += 1
        self.current_step_started = False

        if self.step_index >= len(self.route_steps):
            finished_route = self.active_route_name
            self.stop_route()
            self.publish_status(f"Route finished: {finished_route}")

    def control_loop(self):
        if self.active_route_name is None:
            return

        if self.x is None or self.y is None or self.yaw is None:
            self.stop_robot()
            self.publish_status_limited("Waiting for /odom...")
            return

        if self.step_index >= len(self.route_steps):
            self.stop_route()
            return

        if not self.current_step_started:
            self.start_current_step()

        action, value = self.route_steps[self.step_index]

        if action == "forward":
            self.do_straight_move(distance=value, direction=1.0)

        elif action == "backward":
            self.do_straight_move(distance=value, direction=-1.0)

        elif action == "left":
            self.do_turn()

        elif action == "right":
            self.do_turn()

        elif action == "stop":
            self.stop_robot()
            elapsed = time.time() - self.step_start_time
            if elapsed >= float(value):
                self.finish_current_step()

        else:
            self.publish_status(f"Unknown step action: {action}")
            self.stop_route()

    def do_straight_move(self, distance, direction):
        # Obstacle stop/resume
        if direction > 0 and self.front_min < self.front_stop_distance:
            self.stop_robot()
            self.publish_status_limited(
                f"Front obstacle detected: {self.front_min:.2f} m. Waiting..."
            )
            return

        if direction < 0 and self.rear_min < self.rear_stop_distance:
            self.stop_robot()
            self.publish_status_limited(
                f"Rear obstacle detected: {self.rear_min:.2f} m. Waiting..."
            )
            return

        dx = self.x - self.start_x
        dy = self.y - self.start_y
        traveled = math.sqrt(dx * dx + dy * dy)

        error = distance - traveled

        if error <= self.distance_tolerance:
            self.finish_current_step()
            return

        speed = self.kp_distance * error
        speed = clamp(speed, self.min_linear_speed, self.max_linear_speed)

        heading_error = normalize_angle(self.start_yaw - self.yaw)
        angular_correction = self.kp_heading * heading_error
        angular_correction = clamp(
            angular_correction,
            -self.max_angular_speed,
            self.max_angular_speed
        )

        cmd = Twist()
        cmd.linear.x = direction * speed
        cmd.angular.z = angular_correction
        self.cmd_pub.publish(cmd)

    def do_turn(self):
        error = normalize_angle(self.target_yaw - self.yaw)

        if abs(error) <= self.angle_tolerance:
            self.finish_current_step()
            return

        angular_speed = self.kp_turn * error

        if angular_speed > 0:
            angular_speed = clamp(
                angular_speed,
                self.min_angular_speed,
                self.max_angular_speed
            )
        else:
            angular_speed = clamp(
                angular_speed,
                -self.max_angular_speed,
                -self.min_angular_speed
            )

        cmd = Twist()
        cmd.angular.z = angular_speed
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = PIDRouteNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.stop_robot()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
