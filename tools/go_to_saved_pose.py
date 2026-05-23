#!/usr/bin/env python3

import math
import sys
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import tf2_ros


POSE_FILE = Path.home() / "thesis_ws" / "maps" / "rplidar_rf2o_station_poses.yaml"


def normalize_angle(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def yaw_from_quaternion(qx, qy, qz, qw):
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def load_pose(name):
    if not POSE_FILE.exists():
        raise FileNotFoundError(f"Pose file not found: {POSE_FILE}")

    lines = POSE_FILE.read_text().splitlines()
    found = False
    data = {}

    for line in lines:
        if line.startswith(f"{name}:"):
            found = True
            continue

        if found:
            if line and not line.startswith(" "):
                break

            line = line.strip()
            if ":" in line:
                key, value = line.split(":", 1)
                data[key.strip()] = float(value.strip())

    if not found:
        raise KeyError(f"Pose '{name}' not found in {POSE_FILE}")

    return data["x"], data["y"], data["yaw"]


class GoToSavedPose(Node):
    def __init__(self, target_name):
        super().__init__("go_to_saved_pose")
        self.target_name = target_name
        self.target_x, self.target_y, self.target_yaw = load_pose(target_name)

        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer, self)

        self.get_logger().info(f"Target: {target_name}")
        self.get_logger().info(
            f"x={self.target_x:.3f}, y={self.target_y:.3f}, yaw={self.target_yaw:.3f}"
        )

    def stop(self):
        msg = Twist()
        self.cmd_pub.publish(msg)

    def get_current_pose(self):
        tf = self.buffer.lookup_transform("map", "base_link", rclpy.time.Time())
        t = tf.transform.translation
        q = tf.transform.rotation
        yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        return t.x, t.y, yaw

    def run(self):
        rate = self.create_rate(10)

        max_forward_speed = 0.15
        max_turn_speed = 0.25

        goal_tolerance = 0.18
        yaw_tolerance = math.radians(10)

        start_time = time.time()
        timeout_sec = 60.0

        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)

            if time.time() - start_time > timeout_sec:
                self.get_logger().warn("Timeout. Stopping.")
                self.stop()
                return False

            try:
                x, y, yaw = self.get_current_pose()
            except Exception as e:
                self.get_logger().warn(f"Waiting for map -> base_link TF: {e}")
                self.stop()
                time.sleep(0.2)
                continue

            dx = self.target_x - x
            dy = self.target_y - y
            distance = math.sqrt(dx * dx + dy * dy)

            target_heading = math.atan2(dy, dx)
            heading_error = normalize_angle(target_heading - yaw)
            final_yaw_error = normalize_angle(self.target_yaw - yaw)

            msg = Twist()

            if distance > goal_tolerance:
                if abs(heading_error) > math.radians(15):
                    msg.angular.z = max(-max_turn_speed, min(max_turn_speed, 1.0 * heading_error))
                    msg.linear.x = 0.0
                else:
                    msg.linear.x = min(max_forward_speed, 0.45 * distance)
                    msg.angular.z = max(-max_turn_speed, min(max_turn_speed, 0.8 * heading_error))
            else:
                if abs(final_yaw_error) > yaw_tolerance:
                    msg.angular.z = max(-max_turn_speed, min(max_turn_speed, 0.8 * final_yaw_error))
                    msg.linear.x = 0.0
                else:
                    self.stop()
                    self.get_logger().info("Reached target pose.")
                    return True

            self.cmd_pub.publish(msg)
            self.get_logger().info(
                f"dist={distance:.2f}, heading_err={math.degrees(heading_error):.1f}, final_yaw_err={math.degrees(final_yaw_error):.1f}"
            )

            rate.sleep()


def main():
    if len(sys.argv) < 2:
        print("Usage: python3 go_to_saved_pose.py POSE_NAME")
        sys.exit(1)

    rclpy.init()
    node = GoToSavedPose(sys.argv[1])

    try:
        ok = node.run()
    except KeyboardInterrupt:
        ok = False
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()

    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()

