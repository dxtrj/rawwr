import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import LaserScan


class StateMachineNode(Node):
    def __init__(self):
        super().__init__('state_machine_node')

        self.state = 'STARTUP'
        self.front_distance = float('inf')
        self.left_distance = float('inf')
        self.right_distance = float('inf')

        self.startup_counter = 10
        self.launch_counter = 10
        self.phase_counter = 0
        self.turn_direction = 1.0

        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10
        )

        self.timer = self.create_timer(0.1, self.control_loop)
        self.get_logger().info('Deadline-safe obstacle avoidance started')

    def get_min_valid(self, values):
        valid = [r for r in values if math.isfinite(r) and r > 0.0]
        return min(valid) if valid else float('inf')

    def scan_callback(self, msg):
        if not msg.ranges:
            return

        n = len(msg.ranges)
        center = n // 2

        front_window = msg.ranges[max(0, center - 35):min(n, center + 35)]
        left_window = msg.ranges[min(n, center + 40):min(n, center + 110)]
        right_window = msg.ranges[max(0, center - 110):max(0, center - 40)]

        self.front_distance = self.get_min_valid(front_window)
        self.left_distance = self.get_min_valid(left_window)
        self.right_distance = self.get_min_valid(right_window)

    def publish_cmd(self, linear_x, angular_z):
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'base_link'
        cmd.twist.linear.x = linear_x
        cmd.twist.angular.z = angular_z
        self.cmd_pub.publish(cmd)

    def control_loop(self):
        enter_avoid = 1.00
        emergency = 0.50

        if self.state == 'STARTUP':
            self.publish_cmd(0.0, 0.0)
            self.startup_counter -= 1
            if self.startup_counter <= 0:
                self.state = 'LAUNCH_FORWARD'

        elif self.state == 'LAUNCH_FORWARD':
            # force a short straight launch so it does not immediately spin
            self.publish_cmd(0.02, 0.0)
            self.launch_counter -= 1
            if self.launch_counter <= 0:
                self.state = 'MOVE_FORWARD'

        elif self.state == 'MOVE_FORWARD':
            if self.front_distance < enter_avoid:
                if self.left_distance >= self.right_distance:
                    self.turn_direction = 1.0
                else:
                    self.turn_direction = -1.0

                self.state = 'BACK_UP'
                self.phase_counter = 0
                self.publish_cmd(0.0, 0.0)
            else:
                self.publish_cmd(0.025, 0.0)

        elif self.state == 'BACK_UP':
            self.phase_counter += 1
            self.publish_cmd(-0.03, 0.0)

            if self.phase_counter >= 8:
                self.state = 'TURN'
                self.phase_counter = 0

        elif self.state == 'TURN':
            self.phase_counter += 1

            if self.front_distance < emergency:
                self.publish_cmd(-0.02, 0.45 * self.turn_direction)
            else:
                self.publish_cmd(0.0, 0.45 * self.turn_direction)

            if self.phase_counter >= 12:
                self.state = 'ESCAPE_FORWARD'
                self.phase_counter = 0

        elif self.state == 'ESCAPE_FORWARD':
            self.phase_counter += 1
            self.publish_cmd(0.025, 0.0)

            if self.phase_counter >= 10:
                self.state = 'MOVE_FORWARD'
                self.phase_counter = 0

        self.get_logger().info(
            f'State: {self.state} | Front: {self.front_distance:.2f} | Left: {self.left_distance:.2f} | Right: {self.right_distance:.2f} | Dir: {self.turn_direction} | Count: {self.phase_counter}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = StateMachineNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_cmd(0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
