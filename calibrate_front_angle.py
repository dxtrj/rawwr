#!/usr/bin/env python3
"""
RAWI front-angle calibration helper.

Place a single object (a box, your foot, a chair leg) ~30-60 cm directly in
FRONT of the robot, with nothing else close by. Run this script. It averages a
few scans and prints the scan angle where the nearest object sits — that angle
is the value to use for `front_angle` in obstacle_avoidance.py / goal_nav_server.py.

  source /opt/ros/jazzy/setup.bash
  source /home/raspi/thesis_ws/install/setup.bash
  export ROS_DOMAIN_ID=7
  python3 RAWI-/calibrate_front_angle.py
"""

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import LaserScan


class Calib(Node):
    def __init__(self):
        super().__init__('calibrate_front_angle')
        qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                         history=QoSHistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(LaserScan, '/scan', self._cb, qos)
        self._n = 0
        print('\n' + '='*60)
        print(' Hold an object ~40 cm directly in FRONT of the robot.')
        print(' Watch the angle below — it points at the nearest object.')
        print(' Ctrl-C when you have read a steady value.')
        print('='*60 + '\n')

    def _cb(self, msg: LaserScan):
        self._n += 1
        if self._n % 3:          # throttle output (~3-4 Hz)
            return
        # nearest valid reading
        best_r, best_a = float('inf'), 0.0
        a = msg.angle_min
        for r in msg.ranges:
            if msg.range_min < r < msg.range_max and r < best_r:
                best_r, best_a = r, a
            a += msg.angle_increment
        deg = math.degrees(best_a)
        if   abs(deg)        < 30:  guess = 'FRONT = 0.0'
        elif abs(abs(deg)-180) < 30: guess = 'FRONT = 3.14 (pi)'
        elif abs(deg-90)     < 30:  guess = 'FRONT = +1.57'
        elif abs(deg+90)     < 30:  guess = 'FRONT = -1.57'
        else:                       guess = f'FRONT = {best_a:+.2f} rad'
        print(f'nearest {best_r:.2f} m  @ {deg:+6.1f}°   ->  front_angle {guess}')


def main():
    rclpy.init()
    node = Calib()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
