#!/usr/bin/env python3

import math
import os
import yaml

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


class RouteExecutor(Node):
    def __init__(self):
        super().__init__('route_executor')

        self.route_file = os.path.expanduser(
            '~/thesis_ws/src/thesis_nav/config/routes.yaml'
        )

        self.front_obstacle_threshold = 0.28
        self.front_resume_threshold = 0.32
        self.front_ignore_distance = 0.20
        self.front_sector_samples = 20
        self.blocked_timeout_sec = 15.0

        self.routes = self.load_routes()

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.result_pub = self.create_publisher(String, '/navigation_result', 10)

        self.goal_sub = self.create_subscription(
            String,
            '/navigation_goal',
            self.goal_callback,
            10
        )

        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data
        )

        self.timer = self.create_timer(0.05, self.loop)

        self.active = False
        self.current_route_name = None
        self.current_steps = []
        self.current_step_index = 0
        self.step_start_time = None

        self.obstacle_detected = False
        self.min_front_distance = float('inf')
        self.pause_start_time = None
        self.blocked_start_time = None

        self.get_logger().info(f"Route executor started | route_file={self.route_file}")

    def load_routes(self):
        if not os.path.exists(self.route_file):
            self.get_logger().warning(f"Route file not found: {self.route_file}")
            return {}

        with open(self.route_file, 'r') as f:
            data = yaml.safe_load(f) or {}

        self.get_logger().info(f"Loaded routes: {list(data.keys())}")
        return data

    def now_sec(self):
        return self.get_clock().now().nanoseconds / 1e9

    def publish_cmd(self, linear_x=0.0, angular_z=0.0):
        msg = Twist()
        msg.linear.x = float(linear_x)
        msg.angular.z = float(angular_z)
        self.cmd_pub.publish(msg)

    def stop_robot(self):
        self.publish_cmd(0.0, 0.0)

    def publish_result(self, text):
        msg = String()
        msg.data = text
        self.result_pub.publish(msg)
        self.get_logger().info(f"Published navigation result: {text}")

    def goal_callback(self, msg: String):
        route_name = msg.data.strip()
        if not route_name:
            return

        if route_name not in self.routes:
            self.get_logger().warning(f"Unknown route requested: {route_name}")
            self.stop_robot()
            self.publish_result('failed')
            return

        self.current_route_name = route_name
        self.current_steps = self.routes[route_name]
        self.current_step_index = 0
        self.step_start_time = self.now_sec()
        self.active = True
        self.pause_start_time = None
        self.blocked_start_time = None

        self.get_logger().info(
            f"Starting route: {route_name} | steps={len(self.current_steps)}"
        )

    def scan_callback(self, msg: LaserScan):
        if not msg.ranges:
            self.min_front_distance = float('inf')
            self.obstacle_detected = False
            return

        front_ranges = list(msg.ranges[0:self.front_sector_samples]) + \
                       list(msg.ranges[-self.front_sector_samples:])

        valid_ranges = [
            r for r in front_ranges
            if math.isfinite(r) and self.front_ignore_distance < r < 10.0
        ]

        if valid_ranges:
            self.min_front_distance = min(valid_ranges)

            if self.obstacle_detected:
                self.obstacle_detected = self.min_front_distance < self.front_resume_threshold
            else:
                self.obstacle_detected = self.min_front_distance < self.front_obstacle_threshold
        else:
            self.min_front_distance = float('inf')
            self.obstacle_detected = False

    def current_step(self):
        if not self.active:
            return None
        if self.current_step_index >= len(self.current_steps):
            return None
        return self.current_steps[self.current_step_index]

    def step_is_motion(self, step):
        if step is None:
            return False
        return step.get('type') in ['forward', 'backward', 'turn_left', 'turn_right']

    def execute_step(self, step):
        step_type = step.get('type')
        speed = float(step.get('speed', 0.0))

        if step_type == 'forward':
            self.publish_cmd(speed, 0.0)
        elif step_type == 'backward':
            self.publish_cmd(-abs(speed), 0.0)
        elif step_type == 'turn_left':
            self.publish_cmd(0.0, abs(speed))
        elif step_type == 'turn_right':
            self.publish_cmd(0.0, -abs(speed))
        elif step_type == 'stop':
            self.stop_robot()
        else:
            self.get_logger().warning(f"Unknown step type: {step_type}")
            self.stop_robot()

    def finish_route(self):
        self.stop_robot()
        self.active = False
        self.current_route_name = None
        self.current_steps = []
        self.current_step_index = 0
        self.step_start_time = None
        self.pause_start_time = None
        self.blocked_start_time = None
        self.publish_result('reached')

    def fail_route(self):
        self.stop_robot()
        self.active = False
        self.current_route_name = None
        self.current_steps = []
        self.current_step_index = 0
        self.step_start_time = None
        self.pause_start_time = None
        self.blocked_start_time = None
        self.publish_result('failed')

    def loop(self):
        if not self.active:
            return

        step = self.current_step()
        if step is None:
            self.finish_route()
            return

        duration = float(step.get('duration', 0.0))

        if self.step_is_motion(step) and self.obstacle_detected:
            self.stop_robot()

            if self.pause_start_time is None:
                self.pause_start_time = self.now_sec()

            if self.blocked_start_time is None:
                self.blocked_start_time = self.now_sec()

            blocked_time = self.now_sec() - self.blocked_start_time
            self.get_logger().info(
                f"Obstacle pause | route={self.current_route_name} "
                f"step={self.current_step_index} front={self.min_front_distance:.2f} "
                f"blocked={blocked_time:.2f}s"
            )

            if blocked_time > self.blocked_timeout_sec:
                self.get_logger().warning("Route blocked too long. Failing route.")
                self.fail_route()
            return

        if self.pause_start_time is not None:
            paused_duration = self.now_sec() - self.pause_start_time
            self.step_start_time += paused_duration
            self.pause_start_time = None
            self.blocked_start_time = None

        self.execute_step(step)

        if (self.now_sec() - self.step_start_time) >= duration:
            self.current_step_index += 1
            self.step_start_time = self.now_sec()

            if self.current_step_index < len(self.current_steps):
                next_step = self.current_steps[self.current_step_index]
                self.get_logger().info(
                    f"Advancing to step {self.current_step_index}: {next_step}"
                )
            else:
                self.finish_route()

    def destroy_node(self):
        self.stop_robot()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RouteExecutor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if _name_ == '_main_':
    main()
