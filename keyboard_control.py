#!/usr/bin/env python3

import sys
import select
import termios
import tty

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


HELP = """
Keyboard Manual Control

W = forward
S = backward
A = sideway left
D = sideway right
Q = rotate left
E = rotate right

SPACE = stop
X = exit

The command keeps publishing until you press another key or SPACE.
"""


class KeyboardControl(Node):
    def __init__(self):
        super().__init__('keyboard_manual_control')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.linear_speed = 0.70
        self.side_speed = 0.70
        self.turn_speed = 0.70

        self.current_cmd = Twist()

        self.timer = self.create_timer(0.1, self.publish_current_cmd)

        print(HELP)
        self.get_logger().info("Keyboard manual control started.")

    def publish_current_cmd(self):
        self.pub.publish(self.current_cmd)

    def set_cmd(self, lx=0.0, ly=0.0, az=0.0):
        self.current_cmd = Twist()
        self.current_cmd.linear.x = lx
        self.current_cmd.linear.y = ly
        self.current_cmd.angular.z = az

    def stop(self):
        self.set_cmd(0.0, 0.0, 0.0)
        for _ in range(10):
            self.pub.publish(self.current_cmd)


def get_key(settings):
    tty.setraw(sys.stdin.fileno())
    rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
    key = sys.stdin.read(1) if rlist else ''
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key


def main(args=None):
    settings = termios.tcgetattr(sys.stdin)

    rclpy.init(args=args)
    node = KeyboardControl()

    try:
        while rclpy.ok():
            key = get_key(settings)

            if key == 'w':
                node.set_cmd(lx=node.linear_speed)
                print("FORWARD")

            elif key == 's':
                node.set_cmd(lx=-node.linear_speed)
                print("BACKWARD")

            elif key == 'a':
                node.set_cmd(ly=node.side_speed)
                print("SIDEWAY LEFT")

            elif key == 'd':
                node.set_cmd(ly=-node.side_speed)
                print("SIDEWAY RIGHT")

            elif key == 'q':
                node.set_cmd(az=node.turn_speed)
                print("ROTATE LEFT")

            elif key == 'e':
                node.set_cmd(az=-node.turn_speed)
                print("ROTATE RIGHT")

            elif key == ' ':
                node.stop()
                print("STOP")

            elif key == 'x':
                node.stop()
                print("EXIT")
                break

            rclpy.spin_once(node, timeout_sec=0.01)

    except KeyboardInterrupt:
        pass

    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)


if __name__ == '__main__':
    main()
