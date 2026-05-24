#!/usr/bin/env python3
"""
Autonomous wander node for SLAM mapping.
Drives forward when the path is clear; turns in place when an obstacle is
detected. Publishes to /cmd_vel_raw so the bumper guard still protects
the robot during exploration.

Run ONLY during start_mapping.sh — not during final nav.
"""

import math
import random

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist


class SlamWander(Node):
    def __init__(self):
        super().__init__('slam_wander')

        # front_center_deg: which scan angle points to the robot's physical front.
        #   0   = LiDAR mounted forward (TF rotation = 0)
        #   180 = LiDAR mounted backwards (TF rotation = 3.14159)
        self.declare_parameter('front_center_deg', 0.0)
        self.declare_parameter('front_half_deg', 40.0)   # sector half-width
        self.declare_parameter('stop_distance', 0.55)    # metres — stop if closer
        self.declare_parameter('forward_speed', 0.18)    # m/s
        self.declare_parameter('turn_speed', 0.45)       # rad/s

        fc = math.radians(self.get_parameter('front_center_deg').value)
        fh = math.radians(self.get_parameter('front_half_deg').value)
        self.front_min = fc - fh
        self.front_max = fc + fh
        self.stop_dist   = self.get_parameter('stop_distance').value
        self.fwd_speed   = self.get_parameter('forward_speed').value
        self.turn_speed  = self.get_parameter('turn_speed').value

        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(LaserScan, '/scan', self._scan_cb, 10)

        self.blocked   = False
        self.turning   = False
        self.turn_dir  = 1.0
        self.ticks     = 0
        self.ticks_max = 0

        self.create_timer(0.1, self._control_loop)
        self.get_logger().info(
            f'SLAM wander started → /cmd_vel  front_center={math.degrees(fc):.0f}°  '
            f'stop_dist={self.stop_dist}m  fwd={self.fwd_speed}m/s'
        )

    # ------------------------------------------------------------------ #
    def _angle_in_front(self, angle: float) -> bool:
        """True if 'angle' (radians, raw from LaserScan) is in the front sector."""
        a = angle % (2 * math.pi)
        lo = self.front_min % (2 * math.pi)
        hi = self.front_max % (2 * math.pi)
        if lo <= hi:
            return lo <= a <= hi
        return a >= lo or a <= hi          # sector wraps through 0/2π

    def _scan_cb(self, msg: LaserScan):
        front_ranges = []
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r < 0.05:
                continue
            angle = msg.angle_min + i * msg.angle_increment
            if self._angle_in_front(angle):
                front_ranges.append(r)

        if front_ranges:
            self.blocked = min(front_ranges) < self.stop_dist
        else:
            self.blocked = False

    def _control_loop(self):
        cmd = Twist()

        if not self.blocked and not self.turning:
            # Clear path — drive forward
            cmd.linear.x = self.fwd_speed

        else:
            # Obstacle or still turning
            if not self.turning:
                self.turning   = True
                self.turn_dir  = 1.0 if random.random() > 0.5 else -1.0
                self.ticks     = 0
                # Turn for 2–5 s (at 10 Hz = 20–50 ticks)
                self.ticks_max = random.randint(20, 50)

            cmd.angular.z = self.turn_dir * self.turn_speed
            self.ticks += 1

            if self.ticks >= self.ticks_max and not self.blocked:
                self.turning = False

        self.pub.publish(cmd)


# ------------------------------------------------------------------ #
def main(args=None):
    rclpy.init(args=args)
    node = SlamWander()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())   # stop motors
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
