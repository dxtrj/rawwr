#!/usr/bin/env python3

import math
import re

import rclpy
from rclpy.node import Node

from std_msgs.msg import String
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


def normalize_angle(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class MotorTicksOdom(Node):
    def __init__(self):
        super().__init__('motor_ticks_odom')

        # Adjust these later based on your real robot.
        self.declare_parameter('wheel_radius_m', 0.0485)  # 97 mm diameter / 2
        self.declare_parameter('ticks_per_rev', 600.0)
        self.declare_parameter('track_width_m', 0.30)

        # Use these if one side moves backward in RViz.
        self.declare_parameter('fl_sign', 1.0)
        self.declare_parameter('fr_sign', 1.0)
        self.declare_parameter('rl_sign', 1.0)
        self.declare_parameter('rr_sign', 1.0)

        self.wheel_radius = float(self.get_parameter('wheel_radius_m').value)
        self.ticks_per_rev = float(self.get_parameter('ticks_per_rev').value)
        self.track_width = float(self.get_parameter('track_width_m').value)

        self.fl_sign = float(self.get_parameter('fl_sign').value)
        self.fr_sign = float(self.get_parameter('fr_sign').value)
        self.rl_sign = float(self.get_parameter('rl_sign').value)
        self.rr_sign = float(self.get_parameter('rr_sign').value)

        self.meters_per_tick = (2.0 * math.pi * self.wheel_radius) / self.ticks_per_rev

        self.prev_ticks = None

        self.x = 0.0
        self.y = 0.0
        self.th = 0.0

        self.last_time = self.get_clock().now()
        self.last_vx = 0.0
        self.last_vth = 0.0

        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.create_subscription(String, '/motor_ticks', self.ticks_callback, 10)
        self.create_timer(0.05, self.publish_odom)

        self.get_logger().info('motor_ticks_odom started: /motor_ticks -> /odom and odom -> base_link')
        self.get_logger().info(f'meters_per_tick = {self.meters_per_tick:.8f}')

    def parse_ticks(self, text):
        lower = text.lower()

        # Try labeled format first: FL:123 FR:124 RL:122 RR:125
        patterns = {
            'fl': r'(?:fl|lf|front_left)\s*[:=]\s*(-?\d+)',
            'fr': r'(?:fr|rf|front_right)\s*[:=]\s*(-?\d+)',
            'rl': r'(?:rl|lr|rear_left|back_left)\s*[:=]\s*(-?\d+)',
            'rr': r'(?:rr|rear_right|back_right)\s*[:=]\s*(-?\d+)',
        }

        values = {}
        for key, pattern in patterns.items():
            match = re.search(pattern, lower)
            if match:
                values[key] = int(match.group(1))

        if all(k in values for k in ['fl', 'fr', 'rl', 'rr']):
            return values['fl'], values['fr'], values['rl'], values['rr']

        # Fallback: extract first 4 integers from the string.
        nums = re.findall(r'-?\d+', text)

        if len(nums) >= 4:
            return int(nums[0]), int(nums[1]), int(nums[2]), int(nums[3])

        # If only 2 ticks are sent, treat as left/right.
        if len(nums) >= 2:
            left = int(nums[0])
            right = int(nums[1])
            return left, right, left, right

        return None

    def ticks_callback(self, msg):
        parsed = self.parse_ticks(msg.data)

        if parsed is None:
            self.get_logger().warn(f'Could not parse /motor_ticks: {msg.data}')
            return

        fl, fr, rl, rr = parsed

        current_ticks = (
            fl * self.fl_sign,
            fr * self.fr_sign,
            rl * self.rl_sign,
            rr * self.rr_sign,
        )

        now = self.get_clock().now()

        if self.prev_ticks is None:
            self.prev_ticks = current_ticks
            self.last_time = now
            self.get_logger().info(f'Initial ticks received: FL={fl}, FR={fr}, RL={rl}, RR={rr}')
            return

        dt = (now - self.last_time).nanoseconds / 1e9
        if dt <= 0.0:
            return

        d_fl = (current_ticks[0] - self.prev_ticks[0]) * self.meters_per_tick
        d_fr = (current_ticks[1] - self.prev_ticks[1]) * self.meters_per_tick
        d_rl = (current_ticks[2] - self.prev_ticks[2]) * self.meters_per_tick
        d_rr = (current_ticks[3] - self.prev_ticks[3]) * self.meters_per_tick

        self.prev_ticks = current_ticks
        self.last_time = now

        # Simple differential-style odom using left wheels vs right wheels.
        # Good enough for forward/backward hallway mapping.
        d_left = (d_fl + d_rl) / 2.0
        d_right = (d_fr + d_rr) / 2.0

        d_center = (d_left + d_right) / 2.0
        d_theta = (d_right - d_left) / self.track_width

        heading_mid = self.th + (d_theta / 2.0)

        self.x += d_center * math.cos(heading_mid)
        self.y += d_center * math.sin(heading_mid)
        self.th = normalize_angle(self.th + d_theta)

        self.last_vx = d_center / dt
        self.last_vth = d_theta / dt

    def publish_odom(self):
        now = self.get_clock().now()

        qz = math.sin(self.th / 2.0)
        qw = math.cos(self.th / 2.0)

        t = TransformStamped()
        t.header.stamp = now.to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw

        self.tf_broadcaster.sendTransform(t)

        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.x = 0.0
        odom.pose.pose.orientation.y = 0.0
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        odom.twist.twist.linear.x = self.last_vx
        odom.twist.twist.angular.z = self.last_vth

        # Covariance diagonal: [x, y, z, roll, pitch, yaw], indices 0,7,14,21,28,35
        odom.pose.covariance[0] = 0.10   # x (m^2)
        odom.pose.covariance[7] = 0.10   # y (m^2)
        odom.pose.covariance[35] = 0.20  # yaw (rad^2)
        odom.twist.covariance[0] = 0.05  # vx
        odom.twist.covariance[35] = 0.10 # vyaw

        self.odom_pub.publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = MotorTicksOdom()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
