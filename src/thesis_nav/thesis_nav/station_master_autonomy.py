#!/usr/bin/env python3

import math
import yaml

import rclpy
from rclpy.node import Node

from std_msgs.msg import String, Bool, Int32
from geometry_msgs.msg import PoseStamped


def yaw_to_quaternion(yaw):
    qz = math.sin(yaw / 2.0)
    qw = math.cos(yaw / 2.0)
    return qz, qw


class StationMasterAutonomy(Node):
    def __init__(self):
        super().__init__('station_master_autonomy')

        self.declare_parameter(
            'stations_file',
            '/home/thesis/thesis_ws/config/stations.yaml'
        )

        self.stations_file = self.get_parameter('stations_file').value
        self.stations = self.load_stations(self.stations_file)

        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.pid_stop_pub = self.create_publisher(Bool, '/pid_stop', 10)
        self.status_pub = self.create_publisher(String, '/master_status', 10)

        self.station_command_sub = self.create_subscription(
            String,
            '/station_command',
            self.station_command_callback,
            10
        )

        self.bin_full_sub = self.create_subscription(
            Int32,
            '/bin_full_event',
            self.bin_full_callback,
            10
        )

        self.pid_status_sub = self.create_subscription(
            String,
            '/pid_route_status',
            self.pid_status_callback,
            10
        )

        self.current_target = None
        self.waiting_for_navigation = False

        self.publish_status("Station master autonomy started.")
        self.publish_status(f"Stations file: {self.stations_file}")
        self.publish_status(f"Loaded stations: {list(self.stations.keys())}")
        self.publish_status("Using MAP frame goals.")
        self.publish_status("Send station name to /station_command.")

    def load_stations(self, path):
        try:
            with open(path, 'r') as f:
                data = yaml.safe_load(f)

            if data is None:
                self.get_logger().warn("stations.yaml is empty.")
                return {}

            return data

        except Exception as e:
            self.get_logger().error(f"Failed to load stations file: {e}")
            return {}

    def publish_status(self, text):
        msg = String()
        msg.data = text
        self.status_pub.publish(msg)
        self.get_logger().info(text)

    def send_goal(self, station_name):
        if station_name not in self.stations:
            self.publish_status(f"Unknown station: {station_name}")
            self.publish_status(f"Available stations: {list(self.stations.keys())}")
            return

        station = self.stations[station_name]

        x = float(station.get('x', 0.0))
        y = float(station.get('y', 0.0))
        yaw = float(station.get('yaw', 0.0))

        qz, qw = yaw_to_quaternion(yaw)

        goal_msg = PoseStamped()
        goal_msg.header.frame_id = 'map'
        goal_msg.header.stamp = self.get_clock().now().to_msg()

        goal_msg.pose.position.x = x
        goal_msg.pose.position.y = y
        goal_msg.pose.position.z = 0.0

        goal_msg.pose.orientation.z = qz
        goal_msg.pose.orientation.w = qw

        self.goal_pub.publish(goal_msg)

        self.current_target = station_name
        self.waiting_for_navigation = True

        self.publish_status(
            f"Sent MAP goal to {station_name}: x={x:.3f}, y={y:.3f}, yaw={yaw:.3f}"
        )

    def station_command_callback(self, msg):
        station_name = msg.data.strip()
        self.publish_status(f"Station command received: {station_name}")
        self.send_goal(station_name)

    def bin_full_callback(self, msg):
        bin_id = msg.data

        if bin_id == 0:
            station_name = 'station_1_biodegradable'
        elif bin_id == 1:
            station_name = 'station_1_recyclable'
        elif bin_id == 2:
            station_name = 'station_2_biodegradable'
        elif bin_id == 3:
            station_name = 'station_2_recyclable'
        else:
            self.publish_status(f"Unknown bin_full_event id: {bin_id}")
            return

        self.publish_status(f"Bin full event received. Going to {station_name}")
        self.send_goal(station_name)

    def pid_status_callback(self, msg):
        text = msg.data

        if not self.waiting_for_navigation:
            return

        if "Goal reached" in text:
            self.publish_status(
                f"Navigation reached {self.current_target}. Ready for AprilTag final alignment."
            )
            self.waiting_for_navigation = False

            # Later this is where AprilTag/final homing should start.
            # Example future flow:
            # publish /apriltag_enable = true

        elif "OBSTACLE DETECTED" in text:
            self.publish_status(f"Navigation paused by obstacle while going to {self.current_target}.")

    def stop_pid(self):
        msg = Bool()
        msg.data = True
        self.pid_stop_pub.publish(msg)
        self.publish_status("PID stop sent.")


def main(args=None):
    rclpy.init(args=args)
    node = StationMasterAutonomy()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_pid()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
