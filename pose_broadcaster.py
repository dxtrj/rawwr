#!/usr/bin/env python3
"""
Reads the map → base_link TF at 10 Hz and republishes it as
/robot_pose (geometry_msgs/PoseStamped) for the web dashboard.

Must be run with the ROS 2 environment sourced.
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
import tf2_ros


class PoseBroadcaster(Node):
    def __init__(self):
        super().__init__('pose_broadcaster')
        self.pub         = self.create_publisher(PoseStamped, '/robot_pose', 10)
        self.tf_buffer   = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_timer(0.1, self._timer_cb)

    def _timer_cb(self):
        try:
            t = self.tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time())
            pose = PoseStamped()
            pose.header.frame_id      = 'map'
            pose.header.stamp         = self.get_clock().now().to_msg()
            pose.pose.position.x      = t.transform.translation.x
            pose.pose.position.y      = t.transform.translation.y
            pose.pose.position.z      = 0.0
            pose.pose.orientation     = t.transform.rotation
            self.pub.publish(pose)
        except Exception:
            pass


def main():
    rclpy.init()
    node = PoseBroadcaster()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
