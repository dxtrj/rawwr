#!/usr/bin/env python3

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import Twist, Point
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray


class HybridLidarBumperGuard(Node):
    def __init__(self):
        super().__init__('hybrid_lidar_bumper_guard')

        self.declare_parameter('raw_cmd_topic', '/cmd_vel_raw')
        self.declare_parameter('safe_cmd_topic', '/cmd_vel')
        self.declare_parameter('scan_topic', '/scan')

        # IMPORTANT:
        # 180.0 if raw LiDAR front is reversed.
        # 0.0 if raw LiDAR front is already correct.
        self.declare_parameter('front_center_deg', 180.0)

        # Physical sizes in meters — adjust robot_width to match your actual robot body
        self.declare_parameter('hallway_width', 1.5)   # typical university corridor
        self.declare_parameter('robot_width', 0.40)    # 40 cm body width

        # Front/path safety box
        self.declare_parameter('front_stop_distance', 0.40)
        self.declare_parameter('front_slow_distance', 0.70)
        self.declare_parameter('path_extra_margin', 0.06)

        # Side wall bumper
        self.declare_parameter('side_lookahead', 0.80)
        self.declare_parameter('side_deadband', 0.025)
        self.declare_parameter('side_emergency_distance', 0.12)

        # Your motor usable speeds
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
        self.debug_pub = self.create_publisher(String, '/hybrid_bumper_debug', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/hybrid_bumper_markers', 10)

        self.create_timer(0.05, self.timer_cb)

        self.get_logger().info('Hybrid LiDAR bumper guard started.')
        self.get_logger().info(f'Input raw cmd: {self.raw_cmd_topic}')
        self.get_logger().info(f'Output safe cmd: {self.safe_cmd_topic}')
        self.get_logger().info(f'Scan topic: {self.scan_topic}')
        self.get_logger().info('RViz markers: /hybrid_bumper_markers')
        self.get_logger().info('Debug: /hybrid_bumper_debug')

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

    def scan_to_robot_xy(self, scan):
        """
        Converts raw LiDAR scan into robot-relative points.

        x = forward
        y = left
        front_center_deg decides which raw scan angle is robot forward.
        """
        front_center = float(self.get_parameter('front_center_deg').value)
        points = []

        for i, r in enumerate(scan.ranges):
            if not math.isfinite(r):
                continue
            if r < scan.range_min or r > scan.range_max:
                continue

            raw_deg = self.norm_deg(math.degrees(scan.angle_min + i * scan.angle_increment))
            rel_deg = self.norm_deg(raw_deg - front_center)
            rel_rad = math.radians(rel_deg)

            x = r * math.cos(rel_rad)
            y = r * math.sin(rel_rad)

            points.append((x, y, r, raw_deg))

        return points

    def p(self, x, y, z=0.03):
        pt = Point()
        pt.x = float(x)
        pt.y = float(y)
        pt.z = float(z)
        return pt

    def make_line_marker(self, marker_id, ns, pts, red, green, blue, alpha=1.0):
        m = Marker()
        m.header.frame_id = 'base_link'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = ns
        m.id = marker_id
        m.type = Marker.LINE_STRIP
        m.action = Marker.ADD
        m.scale.x = 0.015
        m.color.r = red
        m.color.g = green
        m.color.b = blue
        m.color.a = alpha
        m.points = pts
        return m

    def make_text_marker(self, marker_id, text, x, y, z=0.18):
        m = Marker()
        m.header.frame_id = 'base_link'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'hybrid_bumper_text'
        m.id = marker_id
        m.type = Marker.TEXT_VIEW_FACING
        m.action = Marker.ADD
        m.pose.position.x = float(x)
        m.pose.position.y = float(y)
        m.pose.position.z = float(z)
        m.scale.z = 0.10
        m.color.r = 1.0
        m.color.g = 1.0
        m.color.b = 1.0
        m.color.a = 1.0
        m.text = text
        return m

    def publish_markers(self, path_half_width, front_stop, front_slow, hallway_half, action, front_dist, left_dist, right_dist):
        markers = MarkerArray()

        # Front/path stop box
        path_box = [
            self.p(0.0, path_half_width),
            self.p(front_stop, path_half_width),
            self.p(front_stop, -path_half_width),
            self.p(0.0, -path_half_width),
            self.p(0.0, path_half_width),
        ]
        markers.markers.append(self.make_line_marker(1, 'path_stop_box', path_box, 1.0, 0.0, 0.0, 1.0))

        # Front slow box
        slow_box = [
            self.p(0.0, path_half_width),
            self.p(front_slow, path_half_width),
            self.p(front_slow, -path_half_width),
            self.p(0.0, -path_half_width),
            self.p(0.0, path_half_width),
        ]
        markers.markers.append(self.make_line_marker(2, 'path_slow_box', slow_box, 1.0, 0.6, 0.0, 0.8))

        # Hallway side reference rails
        rail_left = [self.p(0.0, hallway_half), self.p(front_slow, hallway_half)]
        rail_right = [self.p(0.0, -hallway_half), self.p(front_slow, -hallway_half)]
        markers.markers.append(self.make_line_marker(3, 'left_rail', rail_left, 0.0, 1.0, 0.0, 0.9))
        markers.markers.append(self.make_line_marker(4, 'right_rail', rail_right, 0.0, 1.0, 0.0, 0.9))

        text = f'{action}\nF:{front_dist:.2f} L:{left_dist:.2f} R:{right_dist:.2f}'
        markers.markers.append(self.make_text_marker(5, text, 0.25, 0.0))

        self.marker_pub.publish(markers)

    def timer_cb(self):
        now = self.get_clock().now()

        if (now - self.last_cmd_time).nanoseconds / 1e9 > float(self.get_parameter('cmd_timeout').value):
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
                self.get_logger().warn('No recent scan. Stopping.')
                self.cmd_pub.publish(self.zero_cmd())
                return

        raw = self.latest_cmd
        safe = Twist()

        hallway_width = float(self.get_parameter('hallway_width').value)
        robot_width = float(self.get_parameter('robot_width').value)
        front_stop = float(self.get_parameter('front_stop_distance').value)
        front_slow = float(self.get_parameter('front_slow_distance').value)
        path_extra_margin = float(self.get_parameter('path_extra_margin').value)
        side_lookahead = float(self.get_parameter('side_lookahead').value)
        side_deadband = float(self.get_parameter('side_deadband').value)
        side_emergency = float(self.get_parameter('side_emergency_distance').value)
        normal_linear = float(self.get_parameter('normal_linear').value)
        slow_linear = float(self.get_parameter('slow_linear').value)
        min_turn = float(self.get_parameter('min_turn').value)
        max_turn = float(self.get_parameter('max_turn').value)

        hallway_half = hallway_width / 2.0
        path_half_width = (robot_width / 2.0) + path_extra_margin

        points = self.scan_to_robot_xy(self.latest_scan)

        # Distances
        front_stop_dist = float('inf')
        front_slow_dist = float('inf')
        left_dist = float('inf')
        right_dist = float('inf')

        for x, y, r, raw_deg in points:
            # Only points in front of robot
            if x > 0.0:
                # Travel/path box: person/object/wall in direct path
                if abs(y) <= path_half_width:
                    if x <= front_stop:
                        front_stop_dist = min(front_stop_dist, x)
                    if x <= front_slow:
                        front_slow_dist = min(front_slow_dist, x)

                # Side wall bumper zones
                if x <= side_lookahead:
                    if y > 0.0:
                        left_dist = min(left_dist, y)
                    elif y < 0.0:
                        right_dist = min(right_dist, abs(y))

        moving_forward = raw.linear.x > 0.05

        safe.linear.x = raw.linear.x
        safe.linear.y = 0.0
        safe.angular.z = raw.angular.z

        action = 'PASS'

        if moving_forward:
            # 1. Anything inside the path box = stop and wait
            if front_stop_dist < front_stop:
                safe.linear.x = 0.0
                safe.angular.z = 0.0
                action = 'PATH BLOCKED -> STOP WAIT'

            else:
                safe.linear.x = min(raw.linear.x, normal_linear)

                if front_slow_dist < front_slow:
                    safe.linear.x = slow_linear
                    action = 'PATH NEAR -> SLOW'
                else:
                    action = 'FORWARD'

                # 2. Wall bumper from side distances
                correction = 0.0
                left_valid = math.isfinite(left_dist)
                right_valid = math.isfinite(right_dist)

                if left_valid and right_valid:
                    diff = left_dist - right_dist

                    if left_dist < side_emergency:
                        safe.linear.x = 0.0
                        correction = -max_turn
                        action = 'LEFT SIDE EMERGENCY -> TURN RIGHT'

                    elif right_dist < side_emergency:
                        safe.linear.x = 0.0
                        correction = max_turn
                        action = 'RIGHT SIDE EMERGENCY -> TURN LEFT'

                    elif abs(diff) <= side_deadband:
                        correction = 0.0
                        action += ' + CENTERED'

                    elif diff < 0.0:
                        correction = -min_turn
                        action += ' + LEFT WALL CLOSER -> RIGHT'

                    else:
                        correction = min_turn
                        action += ' + RIGHT WALL CLOSER -> LEFT'

                safe.angular.z = raw.angular.z + correction

                if safe.angular.z > max_turn:
                    safe.angular.z = max_turn
                elif safe.angular.z < -max_turn:
                    safe.angular.z = -max_turn

                if safe.linear.x > 0.05:
                    safe.linear.x = max(safe.linear.x, slow_linear)

        self.cmd_pub.publish(safe)
        self.publish_markers(path_half_width, front_stop, front_slow, hallway_half, action, front_stop_dist, left_dist, right_dist)

        debug = String()
        debug.data = (
            f'action={action} | '
            f'path_front={front_stop_dist:.3f} '
            f'left={left_dist:.3f} right={right_dist:.3f} | '
            f'raw x={raw.linear.x:.2f} z={raw.angular.z:.2f} -> '
            f'safe x={safe.linear.x:.2f} z={safe.angular.z:.2f}'
        )
        self.debug_pub.publish(debug)

        if (now - self.last_log_time).nanoseconds / 1e9 > 0.5:
            self.get_logger().info(debug.data)
            self.last_log_time = now


def main(args=None):
    rclpy.init(args=args)
    node = HybridLidarBumperGuard()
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
