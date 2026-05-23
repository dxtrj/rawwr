#!/usr/bin/env python3

import math
import yaml

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from std_msgs.msg import String

import tf2_ros


def normalize_angle(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def quat_to_yaw(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def clamp(value, low, high):
    return max(low, min(high, value))


class StopGoalDriver(Node):
    def __init__(self):
        super().__init__("stop_goal_driver")

        self.declare_parameter("stops_file", "/home/thesis/thesis_ws/src/thesis_nav/thesis_nav/frame_stops.yaml")
        self.declare_parameter("target", "station1_bio_stop")

        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")

        self.declare_parameter("pos_tolerance", 0.18)
        self.declare_parameter("yaw_tolerance_deg", 10.0)

        self.declare_parameter("max_linear", 0.15)
        self.declare_parameter("max_angular", 0.35)

        self.declare_parameter("k_linear", 0.45)
        self.declare_parameter("k_angular", 1.2)

        self.declare_parameter("heading_tolerance_deg", 14.0)
        self.declare_parameter("final_yaw_enable", True)

        self.stops_file = self.get_parameter("stops_file").value
        self.target_name = self.get_parameter("target").value

        self.map_frame = self.get_parameter("map_frame").value
        self.base_frame = self.get_parameter("base_frame").value
        self.cmd_vel_topic = self.get_parameter("cmd_vel_topic").value

        self.pos_tolerance = float(self.get_parameter("pos_tolerance").value)
        self.yaw_tolerance = math.radians(float(self.get_parameter("yaw_tolerance_deg").value))

        self.max_linear = float(self.get_parameter("max_linear").value)
        self.max_angular = float(self.get_parameter("max_angular").value)

        self.k_linear = float(self.get_parameter("k_linear").value)
        self.k_angular = float(self.get_parameter("k_angular").value)

        self.heading_tolerance = math.radians(float(self.get_parameter("heading_tolerance_deg").value))
        self.final_yaw_enable = bool(self.get_parameter("final_yaw_enable").value)

        self.cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.status_pub = self.create_publisher(String, "/stop_goal_status", 10)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.goal = self.load_goal()

        self.state = "GO_TO_POSITION"
        self.reached = False

        self.get_logger().info("====================================")
        self.get_logger().info("STOP GOAL DRIVER STARTED")
        self.get_logger().info(f"Target stop: {self.target_name}")
        self.get_logger().info(f"Goal x: {self.goal['x']:.3f}")
        self.get_logger().info(f"Goal y: {self.goal['y']:.3f}")
        self.get_logger().info(f"Goal yaw_deg: {self.goal['yaw_deg']:.2f}")
        self.get_logger().info("Using TF map -> base_link")
        self.get_logger().info("This node does NOT use wheel encoder odom.")
        self.get_logger().info("====================================")

        self.timer = self.create_timer(0.10, self.control_loop)

    def load_goal(self):
        try:
            with open(self.stops_file, "r") as f:
                data = yaml.safe_load(f)
        except Exception as e:
            raise RuntimeError(f"Could not open stops file: {self.stops_file}. Error: {e}")

        if self.target_name not in data:
            raise RuntimeError(f"Target '{self.target_name}' not found in {self.stops_file}")

        goal = data[self.target_name]

        required = ["x", "y", "yaw_deg"]
        for key in required:
            if key not in goal:
                raise RuntimeError(f"Missing '{key}' in target '{self.target_name}'")

        return {
            "x": float(goal["x"]),
            "y": float(goal["y"]),
            "yaw_deg": float(goal["yaw_deg"]),
            "yaw": math.radians(float(goal["yaw_deg"])),
        }

    def get_robot_pose(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.base_frame,
                rclpy.time.Time()
            )

            x = transform.transform.translation.x
            y = transform.transform.translation.y
            yaw = quat_to_yaw(transform.transform.rotation)

            return x, y, yaw

        except Exception as e:
            self.get_logger().warn(f"Waiting for TF {self.map_frame} -> {self.base_frame}: {e}")
            return None

    def publish_stop(self):
        msg = Twist()
        self.cmd_pub.publish(msg)

    def publish_status(self, text):
        msg = String()
        msg.data = text
        self.status_pub.publish(msg)

    def control_loop(self):
        if self.reached:
            self.publish_stop()
            return

        pose = self.get_robot_pose()
        if pose is None:
            self.publish_stop()
            return

        x, y, yaw = pose

        goal_x = self.goal["x"]
        goal_y = self.goal["y"]
        goal_yaw = self.goal["yaw"]

        dx = goal_x - x
        dy = goal_y - y

        distance = math.sqrt(dx * dx + dy * dy)
        target_heading = math.atan2(dy, dx)
        heading_error = normalize_angle(target_heading - yaw)
        final_yaw_error = normalize_angle(goal_yaw - yaw)

        cmd = Twist()

        if self.state == "GO_TO_POSITION":
            if distance <= self.pos_tolerance:
                self.publish_stop()
                self.get_logger().info(f"Position reached for {self.target_name}. Distance error: {distance:.3f} m")

                if self.final_yaw_enable:
                    self.state = "FINAL_YAW"
                else:
                    self.state = "DONE"
                return

            if abs(heading_error) > self.heading_tolerance:
                cmd.linear.x = 0.0
                cmd.angular.z = clamp(self.k_angular * heading_error, -self.max_angular, self.max_angular)
            else:
                linear_speed = clamp(self.k_linear * distance, 0.06, self.max_linear)
                angular_speed = clamp(self.k_angular * heading_error, -self.max_angular, self.max_angular)

                cmd.linear.x = linear_speed
                cmd.angular.z = angular_speed

            self.cmd_pub.publish(cmd)

            self.get_logger().info(
                f"[GO] target={self.target_name} dist={distance:.3f} "
                f"heading_err_deg={math.degrees(heading_error):.1f} "
                f"x={x:.3f} y={y:.3f} yaw_deg={math.degrees(yaw):.1f}"
            )

        elif self.state == "FINAL_YAW":
            if abs(final_yaw_error) <= self.yaw_tolerance:
                self.state = "DONE"
                return

            cmd.linear.x = 0.0
            cmd.angular.z = clamp(self.k_angular * final_yaw_error, -self.max_angular, self.max_angular)
            self.cmd_pub.publish(cmd)

            self.get_logger().info(
                f"[YAW] target={self.target_name} yaw_err_deg={math.degrees(final_yaw_error):.1f}"
            )

        elif self.state == "DONE":
            self.publish_stop()
            self.reached = True

            text = f"REACHED:{self.target_name}"
            self.publish_status(text)

            self.get_logger().info("====================================")
            self.get_logger().info(f"REACHED TARGET: {self.target_name}")
            self.get_logger().info("Robot stopped.")
            self.get_logger().info("Now AprilTag node can take over.")
            self.get_logger().info("====================================")


def main(args=None):
    rclpy.init(args=args)

    node = StopGoalDriver()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

