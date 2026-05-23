import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


class MasterAutonomyNav2(Node):
    def __init__(self):
        super().__init__('master_autonomy_nav2')

        self.navigator = BasicNavigator()
        self.sent_goal = False
        self.check_count = 0

        self.timer = self.create_timer(1.0, self.control_loop)
        self.get_logger().info('Master autonomy Nav2 stage started.')

    def make_pose(self, x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()

        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = 0.0

        qz = math.sin(yaw / 2.0)
        qw = math.cos(yaw / 2.0)

        pose.pose.orientation.x = 0.0
        pose.pose.orientation.y = 0.0
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        return pose

    def control_loop(self):
        if not self.sent_goal:
            self.get_logger().info('Waiting for Nav2 to become active...')
            self.navigator.waitUntilNav2Active()

            goal_pose = self.make_pose(1.0, 2.0, 0.0)
            self.get_logger().info('Sending fixed Nav2 goal: x=1.0, y=2.0, yaw=0.0')
            self.navigator.goToPose(goal_pose)
            self.sent_goal = True
            return

        if not self.navigator.isTaskComplete():
            self.check_count += 1
            if self.check_count % 5 == 0:
                feedback = self.navigator.getFeedback()
                if feedback is not None:
                    self.get_logger().info('Nav2 goal still running...')
            return

        result = self.navigator.getResult()

        if result == TaskResult.SUCCEEDED:
            self.get_logger().info('Nav2 goal succeeded!')
        elif result == TaskResult.CANCELED:
            self.get_logger().info('Nav2 goal was canceled.')
        elif result == TaskResult.FAILED:
            self.get_logger().info('Nav2 goal failed.')
        else:
            self.get_logger().info('Nav2 returned unknown result.')

        self.sent_goal = False


def main(args=None):
    rclpy.init(args=args)
    node = MasterAutonomyNav2()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
