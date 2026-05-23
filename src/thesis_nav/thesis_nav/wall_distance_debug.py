#!/usr/bin/env python3

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class WallDistanceDebug(Node):
    def __init__(self):
        super().__init__('wall_distance_debug')
        self.create_subscription(LaserScan, '/scan', self.cb, qos_profile_sensor_data)
        self.last_log = self.get_clock().now()

    def norm_deg(self, deg):
        while deg > 180.0:
            deg -= 360.0
        while deg < -180.0:
            deg += 360.0
        return deg

    def sector_min(self, scan, deg_min, deg_max):
        best = float('inf')
        best_angle = None

        for i, r in enumerate(scan.ranges):
            if not math.isfinite(r):
                continue
            if r < scan.range_min or r > scan.range_max:
                continue

            deg = self.norm_deg(math.degrees(scan.angle_min + i * scan.angle_increment))

            if deg_min <= deg <= deg_max:
                if r < best:
                    best = r
                    best_angle = deg

        return best, best_angle

    def cb(self, scan):
        now = self.get_clock().now()
        if (now - self.last_log).nanoseconds / 1e9 < 0.5:
            return
        self.last_log = now

        front, fa = self.sector_min(scan, -30, 30)
        left, la = self.sector_min(scan, 60, 120)
        right, ra = self.sector_min(scan, -120, -60)

        self.get_logger().info(
            f'FRONT={front:.3f}m @ {fa} deg | LEFT={left:.3f}m @ {la} deg | RIGHT={right:.3f}m @ {ra} deg'
        )


def main(args=None):
    rclpy.init(args=args)
    node = WallDistanceDebug()
    rclpy.spin(node)


if __name__ == '__main__':
    main()
