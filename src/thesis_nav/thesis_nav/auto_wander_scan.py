#!/usr/bin/env python3

import math
import random
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist


class AutoWanderScan(Node):
    def __init__(self):
        super().__init__('auto_wander_scan')

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        self.timer = self.create_timer(0.10, self.control_loop)

        self.front_dist = 10.0
        self.left_dist = 10.0
        self.right_dist = 10.0

        self.state = "forward"
        self.turn_direction = 1.0
        self.state_start_time = self.get_clock().now()
        self.last_scan_time = self.get_clock().now()

        # Speeds for your robot
        # You said 0.1 to 0.5 cannot move the robot, so we use 0.6
        self.forward_speed = 0.6
        self.turn_speed = 0.6

        # Obstacle thresholds in meters
        # Larger because the robot is moving faster
        self.front_stop_distance = 0.85
        self.side_stop_distance = 0.45

        self.get_logger().info("Auto wander started.")
        self.get_logger().info("Robot will move at 0.6 and avoid obstacles using /scan.")
        self.get_logger().info("Keep emergency stop ready.")

    def sector_min(self, msg, angle_min_deg, angle_max_deg):
        values = []

        for i, r in enumerate(msg.ranges):
            angle = msg.angle_min + i * msg.angle_increment
            angle_deg = math.degrees(angle)

            if angle_min_deg <= angle_deg <= angle_max_deg:
                if math.isfinite(r) and r > msg.range_min and r < msg.range_max:
                    values.append(r)

        if not values:
            return 10.0

        return min(values)

    def scan_callback(self, msg):
        self.last_scan_time = self.get_clock().now()

        # Normal front sector
        front_center = self.sector_min(msg, -25, 25)

        # Extra front check for flipped LiDAR orientation
        # This helps because your LiDAR TF uses yaw 3.14159
        front_back_left = self.sector_min(msg, 155, 180)
        front_back_right = self.sector_min(msg, -180, -155)

        # Use the closest detected object from both possible front directions
        self.front_dist = min(front_center, front_back_left, front_back_right)

        # Side sectors
        self.left_dist = self.sector_min(msg, 40, 100)
        self.right_dist = self.sector_min(msg, -100, -40)

    def set_state(self, new_state):
        self.state = new_state
        self.state_start_time = self.get_clock().now()

    def elapsed_in_state(self):
        now = self.get_clock().now()
        return (now - self.state_start_time).nanoseconds / 1e9

    def scan_is_recent(self):
        now = self.get_clock().now()
        age = (now - self.last_scan_time).nanoseconds / 1e9
        return age < 1.0

    def publish_stop(self):
        stop = Twist()
        stop.linear.x = 0.0
        stop.angular.z = 0.0
        self.cmd_pub.publish(stop)

    def control_loop(self):
        cmd = Twist()

        # Safety: stop if scan is missing
        if not self.scan_is_recent():
            self.publish_stop()
            self.get_logger().warn("No recent /scan data. Stopping robot.")
            return

        # If obstacle is in front, choose safer turn direction
        if self.front_dist < self.front_stop_distance:
            if self.left_dist > self.right_dist:
                self.turn_direction = 1.0
            else:
                self.turn_direction = -1.0

            self.set_state("turning")

        if self.state == "forward":
            cmd.linear.x = self.forward_speed
            cmd.angular.z = 0.0

            # Small random turning so the robot explores more area
            if random.random() < 0.03:
                cmd.angular.z = random.choice([-0.15, 0.15])

        elif self.state == "turning":
            cmd.linear.x = 0.0
            cmd.angular.z = self.turn_direction * self.turn_speed

            # Turn for a short time, then go forward if clear
            if self.elapsed_in_state() > 1.2 and self.front_dist > self.front_stop_distance:
                self.set_state("forward")

        # Extra side safety
        if self.left_dist < self.side_stop_distance:
            cmd.linear.x = 0.0
            cmd.angular.z = -self.turn_speed

        if self.right_dist < self.side_stop_distance:
            cmd.linear.x = 0.0
            cmd.angular.z = self.turn_speed

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = AutoWanderScan()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_stop()
        node.get_logger().info("Auto wander stopped. Published stop command.")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
