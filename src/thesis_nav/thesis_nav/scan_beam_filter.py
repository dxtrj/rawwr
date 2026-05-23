#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from sensor_msgs.msg import LaserScan


class ScanBeamFilter(Node):
    def __init__(self):
        super().__init__('scan_beam_filter')

        self.declare_parameter('input_topic', '/scan')
        self.declare_parameter('output_topic', '/scan_filtered')

        # EDIT THESE AFTER USING THE ANGLE FINDER.
        # Format: "start_deg:end_deg"
        self.declare_parameter('blocked_sectors_deg', [
            '-10:10',      # front beam area
            '80:100',      # left beam area
            '-100:-80',    # right beam area
            '170:-170'     # back beam area, wraps around 180/-180
        ])

        self.input_topic = self.get_parameter('input_topic').value
        self.output_topic = self.get_parameter('output_topic').value
        sector_strings = self.get_parameter('blocked_sectors_deg').value

        self.blocked_sectors = []
        for s in sector_strings:
            try:
                start_str, end_str = s.split(':')
                self.blocked_sectors.append((float(start_str), float(end_str)))
            except Exception:
                self.get_logger().warn(f'Invalid sector format: {s}. Use "start:end"')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.sub = self.create_subscription(
            LaserScan,
            self.input_topic,
            self.scan_callback,
            qos
        )

        self.pub = self.create_publisher(
            LaserScan,
            self.output_topic,
            qos
        )

        self.last_log_time = 0.0

        self.get_logger().info('Scan beam filter started')
        self.get_logger().info(f'Input : {self.input_topic}')
        self.get_logger().info(f'Output: {self.output_topic}')
        self.get_logger().info(f'Blocked sectors deg: {self.blocked_sectors}')

    def normalize_deg(self, angle):
        return (angle + 180.0) % 360.0 - 180.0

    def angle_in_sector(self, angle_deg, start_deg, end_deg):
        angle_deg = self.normalize_deg(angle_deg)
        start_deg = self.normalize_deg(start_deg)
        end_deg = self.normalize_deg(end_deg)

        if start_deg <= end_deg:
            return start_deg <= angle_deg <= end_deg

        return angle_deg >= start_deg or angle_deg <= end_deg

    def is_blocked_angle(self, angle_deg):
        for start_deg, end_deg in self.blocked_sectors:
            if self.angle_in_sector(angle_deg, start_deg, end_deg):
                return True
        return False

    def scan_callback(self, msg):
        out = LaserScan()

        out.header = msg.header
        out.angle_min = msg.angle_min
        out.angle_max = msg.angle_max
        out.angle_increment = msg.angle_increment
        out.time_increment = msg.time_increment
        out.scan_time = msg.scan_time
        out.range_min = msg.range_min
        out.range_max = msg.range_max

        out.ranges = list(msg.ranges)
        out.intensities = list(msg.intensities)

        removed_count = 0

        for i in range(len(out.ranges)):
            angle_rad = msg.angle_min + i * msg.angle_increment
            angle_deg = math.degrees(angle_rad)

            if self.is_blocked_angle(angle_deg):
                out.ranges[i] = float('inf')
                if i < len(out.intensities):
                    out.intensities[i] = 0.0
                removed_count += 1

        self.pub.publish(out)

        now = time.time()
        if now - self.last_log_time > 2.0:
            self.get_logger().info(
                f'Published /scan_filtered | removed {removed_count} points'
            )
            self.last_log_time = now


def main(args=None):
    rclpy.init(args=args)
    node = ScanBeamFilter()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
