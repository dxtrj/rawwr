#!/usr/bin/env python3

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import Twist, Point
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray


class LidarVirtualBumperGuard(Node):
    def __init__(self):
        super().__init__('lidar_virtual_bumper_guard')

        self.declare_parameter('raw_cmd_topic', '/cmd_vel_raw')
        self.declare_parameter('safe_cmd_topic', '/cmd_vel')
        self.declare_parameter('scan_topic', '/scan')

        # IMPORTANT:
        # If LiDAR front is reversed, use 180.0.
        # If LiDAR front is already correct, use 0.0.
        self.declare_parameter('front_center_deg', 180.0)

        self.declare_parameter('front_half_width_deg', 30.0)
        self.declare_parameter('side_half_width_deg', 25.0)

        # For your narrow hallway setup
        self.declare_parameter('corridor_width', 0.28)
        self.declare_parameter('robot_width', 0.04)

        self.declare_parameter('front_stop_distance', 0.35)
        self.declare_parameter('front_slow_distance', 0.50)

        self.declare_parameter('side_emergency_distance', 0.08)
        self.declare_parameter('side_deadband', 0.025)

        # Your robot motor deadband settings
        self.declare_parameter('normal_linear', 0.80)
        self.declare_parameter('slow_linear', 0.70)
        self.declare_parameter('min_turn', 0.70)
        self.declare_parameter('max_turn', 0.80)

        self.declare_parameter('cmd_timeout', 0.50)
        self.declare_parameter('stop_if_no_scan', True)

        self.raw_cmd_topic = self.get_parameter('raw_cmd_topic').value
        self.safe_cmd_topic = self.get_parameter('safe_cmd_topic').value
        self.scan_topic = self.get_parameter('scan_topic').value

        self.latest_cmd = Twist()
        self.latest_scan = None
        self.last_cmd_time = self.get_clock().now()
        self.last_scan_time = None
        self.last_log_time = self.get_clock().now()

        self.create_subscription(Twist, self.raw_cmd_topic, self.cmd_cb, 10)
        self.create_subscription(LaserScan, self.scan_topic, self.scan_cb, qos_profile_sensor_data)

        self.cmd_pub = self.create_publisher(Twist, self.safe_cmd_topic, 10)
        self.debug_pub = self.create_publisher(String, '/lidar_bumper_debug', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/lidar_bumper_markers', 10)

        self.create_timer(0.05, self.timer_cb)

        self.get_logger().info('LiDAR virtual bumper guard started.')
        self.get_logger().info(f'Input:  {self.raw_cmd_topic}')
        self.get_logger().info(f'Output: {self.safe_cmd_topic}')
        self.get_logger().info(f'Scan:   {self.scan_topic}')
        self.get_logger().info('RViz MarkerArray topic: /lidar_bumper_markers')
        self.get_logger().info('Debug topic: /lidar_bumper_debug')

    def cmd_cb(self, msg):
        self.latest_cmd = msg
        self.last_cmd_time = self.get_clock().now()

    def scan_cb(self, msg):
        self.latest_scan = msg
        self.last_scan_time = self.get_clock().now()

    def zero_cmd(self):
        return Twist()

    def norm_deg(self, deg):
        while deg > 180.0:
            deg -= 360.0
        while deg < -180.0:
            deg += 360.0
        return deg

    def angle_diff(self, a, b):
        return self.norm_deg(a - b)

    def sector_min(self, scan, center_deg, half_width_deg):
        best = float('inf')
        best_angle = None

        for i, r in enumerate(scan.ranges):
            if not math.isfinite(r):
                continue
            if r < scan.range_min or r > scan.range_max:
                continue

            deg = self.norm_deg(math.degrees(scan.angle_min + i * scan.angle_increment))

            if abs(self.angle_diff(deg, center_deg)) <= half_width_deg:
                if r < best:
                    best = r
                    best_angle = deg

        return best, best_angle

    def make_line_marker(self, marker_id, name, points, r, g, b, a=1.0):
        m = Marker()
        m.header.frame_id = 'base_link'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = name
        m.id = marker_id
        m.type = Marker.LINE_STRIP
        m.action = Marker.ADD
        m.scale.x = 0.015
        m.color.r = r
        m.color.g = g
        m.color.b = b
        m.color.a = a
        m.points = points
        return m

    def make_text_marker(self, marker_id, text, x, y, z=0.15):
        m = Marker()
        m.header.frame_id = 'base_link'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'lidar_bumper_text'
        m.id = marker_id
        m.type = Marker.TEXT_VIEW_FACING
        m.action = Marker.ADD
        m.pose.position.x = x
        m.pose.position.y = y
        m.pose.position.z = z
        m.scale.z = 0.12
        m.color.r = 1.0
        m.color.g = 1.0
        m.color.b = 1.0
        m.color.a = 1.0
        m.text = text
        return m

    def p(self, x, y, z=0.02):
        pt = Point()
        pt.x = float(x)
        pt.y = float(y)
        pt.z = float(z)
        return pt

    def publish_markers(self, front_min, left_min, right_min, action):
        corridor_width = float(self.get_parameter('corridor_width').value)
        robot_width = float(self.get_parameter('robot_width').value)
        front_stop = float(self.get_parameter('front_stop_distance').value)
        front_slow = float(self.get_parameter('front_slow_distance').value)

        half_corridor = corridor_width / 2.0
        half_robot = robot_width / 2.0

        markers = MarkerArray()

        # Robot body box
        rb = [
            self.p(0.10, half_robot),
            self.p(0.10, -half_robot),
            self.p(-0.10, -half_robot),
            self.p(-0.10, half_robot),
            self.p(0.10, half_robot),
        ]
        markers.markers.append(self.make_line_marker(1, 'robot_body', rb, 0.0, 1.0, 0.0, 1.0))

        # Safe corridor visual box
        safe_box = [
            self.p(0.0, half_corridor),
            self.p(front_slow, half_corridor),
            self.p(front_slow, -half_corridor),
            self.p(0.0, -half_corridor),
            self.p(0.0, half_corridor),
        ]
        markers.markers.append(self.make_line_marker(2, 'safe_corridor', safe_box, 0.0, 1.0, 0.0, 0.8))

        # Front stop line
        stop_line = [
            self.p(front_stop, half_corridor),
            self.p(front_stop, -half_corridor),
        ]
        markers.markers.append(self.make_line_marker(3, 'front_stop_line', stop_line, 1.0, 0.0, 0.0, 1.0))

        # Front slow line
        slow_line = [
            self.p(front_slow, half_corridor),
            self.p(front_slow, -half_corridor),
        ]
        markers.markers.append(self.make_line_marker(4, 'front_slow_line', slow_line, 1.0, 0.7, 0.0, 1.0))

        text = f'{action}\nF:{front_min:.2f} L:{left_min:.2f} R:{right_min:.2f}'
        markers.markers.append(self.make_text_marker(5, text, 0.35, 0.0, 0.20))

        self.marker_pub.publish(markers)

    def timer_cb(self):
        now = self.get_clock().now()

        cmd_timeout = float(self.get_parameter('cmd_timeout').value)
        if (now - self.last_cmd_time).nanoseconds / 1e9 > cmd_timeout:
            self.cmd_pub.publish(self.zero_cmd())
            return

        if self.latest_scan is None:
            if bool(self.get_parameter('stop_if_no_scan').value):
                self.cmd_pub.publish(self.zero_cmd())
            else:
                self.cmd_pub.publish(self.latest_cmd)
            return

        if self.last_scan_time is not None:
            if (now - self.last_scan_time).nanoseconds / 1e9 > 1.0:
                self.get_logger().warn('No recent /scan. Stopping.')
                self.cmd_pub.publish(self.zero_cmd())
                return

        scan = self.latest_scan
        raw = self.latest_cmd
        safe = Twist()

        front_center = float(self.get_parameter('front_center_deg').value)
        front_half = float(self.get_parameter('front_half_width_deg').value)
        side_half = float(self.get_parameter('side_half_width_deg').value)

        # Relative to robot front:
        # left = front + 90 degrees
        # right = front - 90 degrees
        left_center = self.norm_deg(front_center + 90.0)
        right_center = self.norm_deg(front_center - 90.0)

        front_stop = float(self.get_parameter('front_stop_distance').value)
        front_slow = float(self.get_parameter('front_slow_distance').value)

        side_emergency = float(self.get_parameter('side_emergency_distance').value)
        side_deadband = float(self.get_parameter('side_deadband').value)

        normal_linear = float(self.get_parameter('normal_linear').value)
        slow_linear = float(self.get_parameter('slow_linear').value)
        min_turn = float(self.get_parameter('min_turn').value)
        max_turn = float(self.get_parameter('max_turn').value)

        front_min, front_a = self.sector_min(scan, front_center, front_half)
        left_min, left_a = self.sector_min(scan, left_center, side_half)
        right_min, right_a = self.sector_min(scan, right_center, side_half)

        safe.linear.x = raw.linear.x
        safe.linear.y = 0.0
        safe.angular.z = raw.angular.z

        action = 'PASS'
        moving_forward = raw.linear.x > 0.05

        if moving_forward:
            # Front obstacle/person/wall: stop and wait
            if front_min < front_stop:
                safe.linear.x = 0.0
                safe.angular.z = 0.0
                action = 'FRONT BLOCKED -> STOP'

            else:
                safe.linear.x = min(raw.linear.x, normal_linear)

                if front_min < front_slow:
                    safe.linear.x = slow_linear
                    action = 'FRONT NEAR -> SLOW'
                else:
                    action = 'FORWARD'

                left_valid = math.isfinite(left_min)
                right_valid = math.isfinite(right_min)

                correction = 0.0

                if left_valid and right_valid:
                    diff = left_min - right_min

                    if left_min < side_emergency:
                        safe.linear.x = 0.0
                        correction = -max_turn
                        action = 'LEFT WALL EMERGENCY -> TURN RIGHT'

                    elif right_min < side_emergency:
                        safe.linear.x = 0.0
                        correction = max_turn
                        action = 'RIGHT WALL EMERGENCY -> TURN LEFT'

                    elif abs(diff) <= side_deadband:
                        correction = 0.0
                        action += ' + CENTERED'

                    elif diff < 0.0:
                        correction = -min_turn
                        action += ' + LEFT CLOSER -> RIGHT'

                    else:
                        correction = min_turn
                        action += ' + RIGHT CLOSER -> LEFT'

                safe.angular.z = raw.angular.z + correction

                if safe.angular.z > max_turn:
                    safe.angular.z = max_turn
                if safe.angular.z < -max_turn:
                    safe.angular.z = -max_turn

                if safe.linear.x > 0.05:
                    safe.linear.x = max(safe.linear.x, slow_linear)

        self.cmd_pub.publish(safe)
        self.publish_markers(front_min, left_min, right_min, action)

        msg = String()
        msg.data = (
            f'action={action} | '
            f'front={front_min:.3f}@{front_a}deg '
            f'left={left_min:.3f}@{left_a}deg '
            f'right={right_min:.3f}@{right_a}deg | '
            f'raw x={raw.linear.x:.2f} z={raw.angular.z:.2f} -> '
            f'safe x={safe.linear.x:.2f} z={safe.angular.z:.2f}'
        )
        self.debug_pub.publish(msg)

        if (now - self.last_log_time).nanoseconds / 1e9 > 0.5:
            self.get_logger().info(msg.data)
            self.last_log_time = now


def main(args=None):
    rclpy.init(args=args)
    node = LidarVirtualBumperGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
