#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from std_msgs.msg import Int32, Float32, Bool, String

# AprilTag IDs
TAG_STATION1_BIO  = 1
TAG_STATION2_BIO  = 2
TAG_DOCK          = 3
TAG_DISPOSAL      = 4
TAG_REPLACEMENT   = 5

# Distance thresholds
SLOW_DISTANCE        = 0.50
VERY_SLOW_DISTANCE   = 0.30
SAFETY_STOP_DISTANCE = 0.18

CAMERA_CENTER_X  = 320.0
CENTER_TOLERANCE = 80.0


class AprilTagApproachNode(Node):
    def __init__(self):
        super().__init__("apriltag_approach_node")

        self.cmd_pub      = self.create_publisher(Twist,  "/cmd_vel",          10)
        self.actuator_pub = self.create_publisher(String, "/actuator/command",  10)

        self.create_subscription(Bool,    "/apriltag/seen",          self.tag_seen_callback,     10)
        self.create_subscription(Int32,   "/apriltag/id",            self.tag_id_callback,       10)
        self.create_subscription(Float32, "/apriltag/distance",      self.tag_distance_callback, 10)
        self.create_subscription(Float32, "/apriltag/center_x",      self.tag_center_callback,   10)
        self.create_subscription(Bool,    "/actuator/limit_switch",  self.limit_switch_callback, 10)

        self.tag_seen          = False
        self.tag_id            = -1
        self.tag_distance      = 999.0
        self.tag_center_x      = CAMERA_CENTER_X
        self.limit_switch_pressed = False
        self.lock_sent         = False

        self.target_tag_id     = TAG_STATION1_BIO

        self.timer = self.create_timer(0.1, self.control_loop)
        self.get_logger().info("AprilTag approach node started.")
        self.get_logger().info(f"Tag IDs — Station1:{TAG_STATION1_BIO} Station2:{TAG_STATION2_BIO} "
                               f"Dock:{TAG_DOCK} Disposal:{TAG_DISPOSAL} Replacement:{TAG_REPLACEMENT}")

    def tag_seen_callback(self, msg):      self.tag_seen           = msg.data
    def tag_id_callback(self, msg):        self.tag_id             = msg.data
    def tag_distance_callback(self, msg):  self.tag_distance       = msg.data
    def tag_center_callback(self, msg):    self.tag_center_x       = msg.data
    def limit_switch_callback(self, msg):  self.limit_switch_pressed = msg.data

    def send_movement(self, linear_x, angular_z):
        msg = Twist()
        msg.linear.x  = float(linear_x)
        msg.angular.z = float(angular_z)
        self.cmd_pub.publish(msg)

    def stop_robot(self):
        self.send_movement(0.0, 0.0)

    def send_actuator_command(self, command):
        msg = String()
        msg.data = command
        self.actuator_pub.publish(msg)
        self.get_logger().info(f"Actuator command sent: {command}")

    def control_loop(self):
        if self.limit_switch_pressed:
            self.stop_robot()
            if not self.lock_sent:
                self.get_logger().info("Limit switch pressed. Locking adapter/bin.")
                self.send_actuator_command("LOCK")
                self.lock_sent = True
            return

        if not self.tag_seen:
            self.lock_sent = False
            self.send_movement(0.0, 0.25)
            return

        if self.tag_id != self.target_tag_id:
            self.send_movement(0.0, 0.20)
            return

        if self.tag_distance <= SAFETY_STOP_DISTANCE:
            self.stop_robot()
            self.get_logger().warning("AprilTag very close but limit switch not pressed.")
            return

        error_x = self.tag_center_x - CAMERA_CENTER_X

        if error_x < -CENTER_TOLERANCE:
            angular_z = 0.30
        elif error_x > CENTER_TOLERANCE:
            angular_z = -0.30
        else:
            angular_z = 0.0

        if self.tag_distance <= VERY_SLOW_DISTANCE:
            linear_x = 0.08
        elif self.tag_distance <= SLOW_DISTANCE:
            linear_x = 0.15
        else:
            linear_x = 0.25

        self.send_movement(linear_x, angular_z)


def main():
    rclpy.init()
    node = AprilTagApproachNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.stop_robot()
    finally:
        node.stop_robot()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
