#!/usr/bin/env python3

import cv2
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32, Float32, Bool
from pyapriltags import Detector


TAG_SIZE = 0.10  # 10 cm AprilTag


class AprilTagNode(Node):
    def __init__(self):
        super().__init__("apriltag_node")

        self.tag_id_pub       = self.create_publisher(Int32,   "/apriltag/id",       10)
        self.tag_distance_pub = self.create_publisher(Float32, "/apriltag/distance", 10)
        self.tag_center_pub   = self.create_publisher(Float32, "/apriltag/center_x", 10)
        self.tag_seen_pub     = self.create_publisher(Bool,    "/apriltag/seen",     10)

        self.detector = Detector(families="tag36h11", nthreads=2)

        self.cap = cv2.VideoCapture(0)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH,  640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

        width  = self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)
        height = self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)

        self.fx = 0.9 * width
        self.fy = 0.9 * width
        self.cx = width  / 2.0
        self.cy = height / 2.0

        self.timer = self.create_timer(0.1, self.loop)
        self.get_logger().info("AprilTag node started.")
        self.get_logger().info(f"Camera: {int(width)}x{int(height)} | fx={self.fx:.1f} cx={self.cx:.1f}")

    def loop(self):
        ret, frame = self.cap.read()

        if not ret:
            self.tag_seen_pub.publish(Bool(data=False))
            return

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        detections = self.detector.detect(
            gray,
            estimate_tag_pose=True,
            camera_params=(self.fx, self.fy, self.cx, self.cy),
            tag_size=TAG_SIZE
        )

        if not detections:
            self.tag_seen_pub.publish(Bool(data=False))
            return

        d = detections[0]

        tag_id   = int(d.tag_id)
        distance = float(d.pose_t[2]) if d.pose_t is not None else 999.0
        center_x = float(d.center[0])

        self.tag_seen_pub.publish(Bool(data=True))
        self.tag_id_pub.publish(Int32(data=tag_id))
        self.tag_distance_pub.publish(Float32(data=distance))
        self.tag_center_pub.publish(Float32(data=center_x))

        self.get_logger().info(
            f"Tag ID={tag_id}  Distance={distance:.2f}m  Center={center_x:.1f}"
        )

    def destroy_node(self):
        if self.cap.isOpened():
            self.cap.release()
        super().destroy_node()


def main():
    rclpy.init()
    node = AprilTagNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
