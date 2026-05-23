#!/usr/bin/env python3

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan


class DoorwaySafeMagnetShield(Node):
    def __init__(self):
        super().__init__('doorway_safe_magnet_shield')

        self.declare_parameter('raw_cmd_topic', '/cmd_vel_raw')
        self.declare_parameter('safe_cmd_topic', '/cmd_vel')
        self.declare_parameter('scan_topic', '/scan')

        # Change to 0.0 / 90.0 / -90.0 / 180.0 if front direction is wrong
        self.declare_parameter('front_center_deg', 180.0)

        self.declare_parameter('front_half_width_deg', 35.0)
        self.declare_parameter('side_half_width_deg', 35.0)

        # Doorway-safe distances for 1.903 m doorway and 0.40 m robot
        self.declare_parameter('front_stop_distance', 0.90)
        self.declare_parameter('front_slow_distance', 1.30)

        # Side logic:
        # emergency = rotate only
        # push = steer away while still moving
        self.declare_parameter('side_emergency_distance', 0.35)
        self.declare_parameter('side_push_distance', 0.65)

        # Your usable speed range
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

        self.create_timer(0.05, self.timer_cb)

        self.get_logger().info('DOORWAY-SAFE MAGNET SHIELD started.')
        self.get_logger().info(f'Input:  {self.raw_cmd_topic}')
        self.get_logger().info(f'Output: {self.safe_cmd_topic}')
        self.get_logger().info(f'Scan:   {self.scan_topic}')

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

            raw_deg = self.norm_deg(math.degrees(scan.angle_min + i * scan.angle_increment))

            if abs(self.angle_diff(raw_deg, center_deg)) <= half_width_deg:
                if r < best:
                    best = r
                    best_angle = raw_deg

        return best, best_angle

    def clamp(self, value, low, high):
        return max(low, min(high, value))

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
                self.get_logger().warn('No recent /scan. Stopping.')
                self.cmd_pub.publish(self.zero_cmd())
                return

        scan = self.latest_scan
        raw = self.latest_cmd
        safe = Twist()

        front_center = float(self.get_parameter('front_center_deg').value)
        front_half = float(self.get_parameter('front_half_width_deg').value)
        side_half = float(self.get_parameter('side_half_width_deg').value)

        left_center = self.norm_deg(front_center + 90.0)
        right_center = self.norm_deg(front_center - 90.0)

        front_stop = float(self.get_parameter('front_stop_distance').value)
        front_slow = float(self.get_parameter('front_slow_distance').value)
        side_emergency = float(self.get_parameter('side_emergency_distance').value)
        side_push = float(self.get_parameter('side_push_distance').value)

        normal_linear = float(self.get_parameter('normal_linear').value)
        slow_linear = float(self.get_parameter('slow_linear').value)
        min_turn = float(self.get_parameter('min_turn').value)
        max_turn = float(self.get_parameter('max_turn').value)

        front_min, front_angle = self.sector_min(scan, front_center, front_half)
        left_min, left_angle = self.sector_min(scan, left_center, side_half)
        right_min, right_angle = self.sector_min(scan, right_center, side_half)

        safe.linear.x = raw.linear.x
        safe.linear.y = 0.0
        safe.angular.z = raw.angular.z

        action = 'PASS'
        moving_forward = raw.linear.x > 0.05

        if moving_forward:
            left_valid = math.isfinite(left_min)
            right_valid = math.isfinite(right_min)

            # 1. Front blocked: rotate only toward clearer side
            if front_min < front_stop:
                safe.linear.x = 0.0

                if left_valid and right_valid:
                    if left_min >= right_min:
                        safe.angular.z = max_turn
                        action = 'FRONT BLOCKED -> ROTATE LEFT'
                    else:
                        safe.angular.z = -max_turn
                        action = 'FRONT BLOCKED -> ROTATE RIGHT'
                else:
                    safe.angular.z = max_turn
                    action = 'FRONT BLOCKED -> ROTATE LEFT DEFAULT'

            else:
                # 2. Normal forward / slow forward
                if front_min < front_slow:
                    safe.linear.x = slow_linear
                    action = 'FRONT NEAR -> SLOW'
                else:
                    safe.linear.x = min(raw.linear.x, normal_linear)
                    action = 'FORWARD'

                correction = 0.0

                # 3. Doorway-safe side logic:
                # Do NOT compare left vs right unless one side is actually close.
                if left_valid and left_min < side_emergency:
                    safe.linear.x = 0.0
                    correction = -max_turn
                    action = 'LEFT WALL EMERGENCY -> ROTATE RIGHT'

                elif right_valid and right_min < side_emergency:
                    safe.linear.x = 0.0
                    correction = max_turn
                    action = 'RIGHT WALL EMERGENCY -> ROTATE LEFT'

                elif left_valid and left_min < side_push:
                    correction = -min_turn
                    action += ' + LEFT WALL CLOSE -> STEER RIGHT'

                elif right_valid and right_min < side_push:
                    correction = min_turn
                    action += ' + RIGHT WALL CLOSE -> STEER LEFT'

                else:
                    correction = 0.0
                    action += ' + SIDE CLEAR'

                safe.angular.z = raw.angular.z + correction
                safe.angular.z = self.clamp(safe.angular.z, -max_turn, max_turn)

                if safe.linear.x > 0.05:
                    safe.linear.x = max(safe.linear.x, slow_linear)

        self.cmd_pub.publish(safe)

        if (now - self.last_log_time).nanoseconds / 1e9 > 0.5:
            self.get_logger().info(
                f'{action} | '
                f'front={front_min:.3f}@{front_angle} '
                f'left={left_min:.3f}@{left_angle} '
                f'right={right_min:.3f}@{right_angle} | '
                f'raw x={raw.linear.x:.2f} z={raw.angular.z:.2f} -> '
                f'safe x={safe.linear.x:.2f} z={safe.angular.z:.2f}'
            )
            self.last_log_time = now


def main(args=None):
    rclpy.init(args=args)
    node = DoorwaySafeMagnetShield()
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
