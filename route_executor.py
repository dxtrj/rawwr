#!/usr/bin/env python3

import math
import yaml
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy


STATIONS_FILE = "/home/thesis/thesis_ws/config/stations.yaml"
ROUTES_FILE = "/home/thesis/thesis_ws/config/routes.yaml"


def yaw_to_quaternion(yaw):
    qz = math.sin(yaw / 2.0)
    qw = math.cos(yaw / 2.0)
    return qz, qw


class RouteExecutor(Node):
    def __init__(self):
        super().__init__("route_executor")

        self.declare_parameter("route_name", "test_route_1")
        self.route_name = self.get_parameter("route_name").value

        qos = QoSProfile(depth=10)
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        qos.reliability = ReliabilityPolicy.RELIABLE

        self.pose_pub = self.create_publisher(PoseStamped, "/route_target_pose", qos)
        self.name_pub = self.create_publisher(String, "/route_target_name", qos)
        self.marker_pub = self.create_publisher(MarkerArray, "/current_route_target_marker", qos)

        self.result_sub = self.create_subscription(
            String,
            "/navigation_result",
            self.navigation_result_callback,
            10
        )

        with open(STATIONS_FILE, "r") as f:
            self.stations = yaml.safe_load(f)["stations"]

        with open(ROUTES_FILE, "r") as f:
            self.routes = yaml.safe_load(f)["routes"]

        if self.route_name not in self.routes:
            self.get_logger().error(f"Route not found: {self.route_name}")
            return

        self.route = self.routes[self.route_name]
        self.index = 0

        self.get_logger().info(f"Loaded route: {self.route_name}")
        self.get_logger().info("Publishing first target...")
        self.publish_current_target()

    def navigation_result_callback(self, msg):
        if msg.data.lower() == "reached":
            self.get_logger().info("Received navigation_result: reached")
            self.index += 1

            if self.index >= len(self.route):
                self.get_logger().info("Route complete.")
                return

            self.publish_current_target()

    def publish_current_target(self):
        station_name = self.route[self.index]
        station = self.stations[station_name]

        x = float(station["x"])
        y = float(station["y"])
        yaw = float(station["yaw"])
        qz, qw = yaw_to_quaternion(yaw)

        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = 0.0
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw

        name_msg = String()
        name_msg.data = station_name

        marker_array = MarkerArray()

        sphere = Marker()
        sphere.header.frame_id = "map"
        sphere.header.stamp = self.get_clock().now().to_msg()
        sphere.ns = "current_route_target"
        sphere.id = 0
        sphere.type = Marker.SPHERE
        sphere.action = Marker.ADD
        sphere.pose.position.x = x
        sphere.pose.position.y = y
        sphere.pose.position.z = 0.25
        sphere.scale.x = 0.6
        sphere.scale.y = 0.6
        sphere.scale.z = 0.6
        sphere.color.r = 1.0
        sphere.color.g = 1.0
        sphere.color.b = 0.0
        sphere.color.a = 1.0
        marker_array.markers.append(sphere)

        arrow = Marker()
        arrow.header.frame_id = "map"
        arrow.header.stamp = self.get_clock().now().to_msg()
        arrow.ns = "current_route_target_arrow"
        arrow.id = 1
        arrow.type = Marker.ARROW
        arrow.action = Marker.ADD
        arrow.pose.position.x = x
        arrow.pose.position.y = y
        arrow.pose.position.z = 0.35
        arrow.pose.orientation.z = qz
        arrow.pose.orientation.w = qw
        arrow.scale.x = 1.2
        arrow.scale.y = 0.18
        arrow.scale.z = 0.18
        arrow.color.r = 1.0
        arrow.color.g = 0.0
        arrow.color.b = 0.0
        arrow.color.a = 1.0
        marker_array.markers.append(arrow)

        text = Marker()
        text.header.frame_id = "map"
        text.header.stamp = self.get_clock().now().to_msg()
        text.ns = "current_route_target_text"
        text.id = 2
        text.type = Marker.TEXT_VIEW_FACING
        text.action = Marker.ADD
        text.pose.position.x = x
        text.pose.position.y = y
        text.pose.position.z = 1.0
        text.scale.z = 0.45
        text.color.r = 1.0
        text.color.g = 1.0
        text.color.b = 0.0
        text.color.a = 1.0
        text.text = "TARGET: " + station_name
        marker_array.markers.append(text)

        self.pose_pub.publish(pose)
        self.name_pub.publish(name_msg)
        self.marker_pub.publish(marker_array)

        self.get_logger().info(
            f"Target {self.index + 1}/{len(self.route)}: "
            f"{station_name} | x={x:.2f}, y={y:.2f}, yaw={yaw:.2f}"
        )


def main(args=None):
    rclpy.init(args=args)
    node = RouteExecutor()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

