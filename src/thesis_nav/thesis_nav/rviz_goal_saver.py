#!/usr/bin/env python3

import math
import yaml
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped


class RvizGoalSaver(Node):
    def __init__(self):
        super().__init__('rviz_goal_saver')

        self.declare_parameter('target_name', 'test_stop')
        self.declare_parameter('stops_file', '/home/thesis/thesis_ws/src/thesis_nav/thesis_nav/frame_stops.yaml')
        self.declare_parameter('goal_topic', '/goal_pose')
        self.declare_parameter('save_once', True)

        self.target_name = self.get_parameter('target_name').value
        self.stops_file = self.get_parameter('stops_file').value
        self.goal_topic = self.get_parameter('goal_topic').value
        self.save_once = bool(self.get_parameter('save_once').value)

        self.sub = self.create_subscription(PoseStamped, self.goal_topic, self.goal_cb, 10)

        self.get_logger().info('RViz Goal Saver started.')
        self.get_logger().info(f'Click 2D Goal Pose in RViz to save: {self.target_name}')
        self.get_logger().info(f'Saving to: {self.stops_file}')
        self.get_logger().info(f'Listening to: {self.goal_topic}')

    def yaw_from_quat(self, q):
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def goal_cb(self, msg):
        x = float(msg.pose.position.x)
        y = float(msg.pose.position.y)
        yaw = math.degrees(self.yaw_from_quat(msg.pose.orientation))

        try:
            with open(self.stops_file, 'r') as f:
                data = yaml.safe_load(f) or {}
        except FileNotFoundError:
            data = {}

        data[self.target_name] = {
            'x': round(x, 3),
            'y': round(y, 3),
            'yaw_deg': round(yaw, 1),
        }

        with open(self.stops_file, 'w') as f:
            yaml.safe_dump(data, f, sort_keys=False)

        self.get_logger().info(
            f'SAVED {self.target_name}: x={x:.3f}, y={y:.3f}, yaw_deg={yaw:.1f}, frame={msg.header.frame_id}'
        )

        if self.save_once:
            rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = RvizGoalSaver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
