#!/usr/bin/env python3
"""
Simple direct navigation with obstacle detection.
Usage: python3 simple_nav.py <target_x> <target_y> [yaw_deg]
Example: python3 simple_nav.py -1.3745 -0.5458 175.39
"""
import math
import sys
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
import tf2_ros


class SimpleNav(Node):
    def __init__(self, target_x, target_y, target_yaw_deg=None):
        super().__init__('simple_nav')
        self.target_x = target_x
        self.target_y = target_y
        self.target_yaw = math.radians(target_yaw_deg) if target_yaw_deg is not None else None

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.timer = self.create_timer(0.1, self.control_loop)
        self.done = False
        self.obstacle_ahead = False
        self._clear_count = 0
        self._CLEAR_NEEDED = 5

        self.create_subscription(LaserScan, '/scan', self.scan_cb,
            rclpy.qos.QoSProfile(depth=10,
                reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT))

        self.get_logger().info(f'Navigating to ({target_x:.3f}, {target_y:.3f})')
        self.get_logger().info('Press Ctrl+C to stop.')

    def scan_cb(self, msg: LaserScan):
        n = len(msg.ranges)
        front_indices = list(range(n//2 - n//6, n//2 + n//6))
        front_ranges = [msg.ranges[i] for i in front_indices
                        if msg.range_min < msg.ranges[i] < msg.range_max]
        if not front_ranges:
            return
        blocked = min(front_ranges) < 0.40
        if blocked:
            self._clear_count = 0
            self.obstacle_ahead = True
        else:
            self._clear_count += 1
            if self._clear_count >= self._CLEAR_NEEDED:
                self.obstacle_ahead = False

    def get_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('odom', 'base_link', rclpy.time.Time())
            x = t.transform.translation.x
            y = t.transform.translation.y
            q = t.transform.rotation
            yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
            return x, y, yaw
        except Exception as e:
            self.get_logger().warn(f'Waiting for TF: {e}')
            return None

    def control_loop(self):
        if self.done:
            return

        if self.obstacle_ahead:
            self.cmd_pub.publish(Twist())
            self.get_logger().warn('OBSTACLE DETECTED — waiting...')
            return

        pose = self.get_pose()
        if pose is None:
            return

        x, y, yaw = pose
        dx = self.target_x - x
        dy = self.target_y - y
        distance = math.hypot(dx, dy)

        self.get_logger().info(f'Pos: ({x:.2f},{y:.2f}) | Distance to goal: {distance:.2f}m')

        if distance < 0.25:
            if self.target_yaw is not None:
                yaw_error = math.atan2(math.sin(self.target_yaw - yaw),
                                       math.cos(self.target_yaw - yaw))
                if abs(yaw_error) > 0.1:
                    cmd = Twist()
                    cmd.angular.z = max(-1.0, min(1.0, 1.5 * yaw_error))
                    self.cmd_pub.publish(cmd)
                    return
            self.cmd_pub.publish(Twist())
            self.get_logger().info('REACHED destination!')
            self.done = True
            return

        target_heading = math.atan2(dy, dx)
        heading_error = math.atan2(
            math.sin(target_heading - yaw),
            math.cos(target_heading - yaw)
        )

        cmd = Twist()
        cmd.linear.x = 0.66
        cmd.angular.z = max(-1.0, min(1.0, 1.5 * heading_error))
        self.cmd_pub.publish(cmd)


def main():
    if len(sys.argv) < 3:
        print('Usage: python3 simple_nav.py <target_x> <target_y> [yaw_deg]')
        print('Example: python3 simple_nav.py -1.3745 -0.5458 175.39')
        sys.exit(1)

    yaw = float(sys.argv[3]) if len(sys.argv) >= 4 else None
    rclpy.init()
    node = SimpleNav(float(sys.argv[1]), float(sys.argv[2]), yaw)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.cmd_pub.publish(Twist())
        print('Stopped.')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
