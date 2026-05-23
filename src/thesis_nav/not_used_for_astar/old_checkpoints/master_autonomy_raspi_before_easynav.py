#!/usr/bin/env python3

import math
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import LaserScan
from pyapriltags import Detector


# Test mode:
# Set to a tag ID like 4 to force the robot to focus on one target only.
# Set back to None for normal mission-state behavior.
TEST_TARGET_ID = 4


TAG_ROLE_MAP = {
    0: "STATION_1_BIODEGRADABLE",
    1: "STATION_1_RECYCLABLE",
    2: "STATION_2_BIODEGRADABLE",
    3: "STATION_2_RECYCLABLE",
    4: "DOCKING_STATION",
    5: "DISPOSAL_BIODEGRADABLE",
    6: "DISPOSAL_RECYCLABLE",
    10: "ST1_REPLACE_BIODEGRADABLE",
    11: "ST1_REPLACE_RECYCLABLE",
    12: "ST2_REPLACE_BIODEGRADABLE",
    13: "ST2_REPLACE_RECYCLABLE",
}

DISPOSAL_MAP = {
    0: 5,
    1: 6,
    2: 5,
    3: 6,
}

REPLACEMENT_MAP = {
    0: 10,
    1: 11,
    2: 12,
    3: 13,
}


class MasterAutonomy(Node):
    def __init__(self):
        super().__init__('master_autonomy')

        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data
        )

        self.detector_25 = Detector(families="tag25h9", nthreads=2)
        self.detector_36 = Detector(families="tag36h11", nthreads=2)

        self.cap = cv2.VideoCapture(0)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

        self.width = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        self.height = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))

        self.fx = 0.9 * self.width
        self.fy = 0.9 * self.width
        self.cx = self.width / 2.0
        self.cy = self.height / 2.0

        self.current_mission_state = "IDLE"
        self.last_emptied_station = None

        self.obstacle_detected = False
        self.min_front_distance = float('inf')

        self.startup_counter = 20
        self.search_turn_direction = 1.0
        self.debug_counter = 0

        self.timer = self.create_timer(0.1, self.brain_loop)
        self.get_logger().info("Master autonomy active on Raspberry Pi.")

    def publish_cmd(self, linear_x: float, angular_z: float):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = float(linear_x)
        msg.twist.angular.z = float(angular_z)
        self.cmd_pub.publish(msg)

    def scan_callback(self, msg: LaserScan):
        if not msg.ranges:
            self.min_front_distance = float('inf')
            self.obstacle_detected = False
            return

        # Front sector: a little to the left and right of straight ahead
        front_ranges = list(msg.ranges[0:35]) + list(msg.ranges[-35:])

        # Ignore super-close hits that may be robot body/self-reflection
        valid_ranges = [
            r for r in front_ranges
            if math.isfinite(r) and 0.20 < r < 10.0
        ]

        if valid_ranges:
            self.min_front_distance = min(valid_ranges)
            self.obstacle_detected = self.min_front_distance < 0.35
        else:
            self.min_front_distance = float('inf')
            self.obstacle_detected = False

    def get_target_for_state(self):
        if TEST_TARGET_ID is not None:
            return TEST_TARGET_ID

        if self.current_mission_state == "IDLE":
            return 4
        if self.current_mission_state == "SEARCHING_FOR_FULL_BIN":
            return "ANY_STATION"
        if self.current_mission_state == "GOING_TO_DISPOSAL":
            return DISPOSAL_MAP.get(self.last_emptied_station)
        if self.current_mission_state == "GETTING_REPLACEMENT":
            return REPLACEMENT_MAP.get(self.last_emptied_station)
        if self.current_mission_state == "RETURNING_TO_STATION":
            return self.last_emptied_station
        if self.current_mission_state == "RETURNING_TO_DOCK":
            return 4
        return None

    def detect_tag(self, gray):
        detections = self.detector_25.detect(
            gray,
            estimate_tag_pose=True,
            camera_params=(self.fx, self.fy, self.cx, self.cy),
            tag_size=0.10,
        )

        if not detections:
            detections = self.detector_36.detect(
                gray,
                estimate_tag_pose=True,
                camera_params=(self.fx, self.fy, self.cx, self.cy),
                tag_size=0.10,
            )

        return detections

    def select_target_detection(self, detections, target_id):
        if not detections:
            return None

        for d in detections:
            if target_id == "ANY_STATION" and int(d.tag_id) in [0, 1, 2, 3]:
                return d
            if int(d.tag_id) == target_id:
                return d

        return None

    def advance_mission(self, reached_tag):
        if TEST_TARGET_ID is not None:
            self.get_logger().info(
                f"Test mode active. Reached tag {reached_tag}. Mission advance disabled."
            )
            return

        if self.current_mission_state == "IDLE":
            self.current_mission_state = "SEARCHING_FOR_FULL_BIN"
            self.get_logger().info("Mission started. Searching for full bin.")

        elif self.current_mission_state == "SEARCHING_FOR_FULL_BIN":
            self.last_emptied_station = reached_tag
            self.current_mission_state = "GOING_TO_DISPOSAL"
            self.get_logger().info(
                f"Loaded {TAG_ROLE_MAP[reached_tag]}. Going to disposal."
            )

        elif self.current_mission_state == "GOING_TO_DISPOSAL":
            self.current_mission_state = "GETTING_REPLACEMENT"
            self.get_logger().info("Disposal done. Getting replacement bin.")

        elif self.current_mission_state == "GETTING_REPLACEMENT":
            self.current_mission_state = "RETURNING_TO_STATION"
            self.get_logger().info("Replacement secured. Returning to station.")

        elif self.current_mission_state == "RETURNING_TO_STATION":
            self.current_mission_state = "RETURNING_TO_DOCK"
            self.get_logger().info("Delivery complete. Returning to dock.")

        elif self.current_mission_state == "RETURNING_TO_DOCK":
            self.current_mission_state = "IDLE"
            self.get_logger().info("Docked. Waiting for next mission.")

    def execute_homing(self, detection):
        tag_id = int(detection.tag_id)
        center_x = float(detection.center[0])

        if hasattr(detection, 'pose_t') and detection.pose_t is not None:
            try:
                z_m = float(detection.pose_t[2][0])
            except (TypeError, IndexError):
                z_m = 999.0
        else:
            z_m = 999.0

        self.get_logger().info(
            f"Homing to tag {tag_id} | center_x={center_x:.1f} | distance={z_m:.2f} m"
        )

        if self.obstacle_detected and self.min_front_distance < min(0.35, z_m - 0.15):
            self.get_logger().info(
                f"Obstacle detected during homing | front distance={self.min_front_distance:.2f}"
            )
            if center_x < self.cx:
                self.publish_cmd(-0.03, -0.45)
            else:
                self.publish_cmd(-0.03, 0.45)
            return

        if z_m < 0.40:
            self.publish_cmd(0.0, 0.0)
            self.get_logger().info(f"Reached target tag {tag_id}")
            self.advance_mission(tag_id)
            return

        if center_x < (self.cx - 80):
            self.get_logger().info("Homing decision: TAG LEFT -> TURN LEFT")
            self.publish_cmd(0.04, 0.30)
        elif center_x > (self.cx + 80):
            self.get_logger().info("Homing decision: TAG RIGHT -> TURN RIGHT")
            self.publish_cmd(0.04, -0.30)
        else:
            self.get_logger().info("Homing decision: TAG CENTERED -> MOVE FORWARD")
            self.publish_cmd(0.07, 0.0)

    def execute_search_wander(self):
        if self.obstacle_detected:
            self.get_logger().info(
                f"Obstacle detected while searching | front distance={self.min_front_distance:.2f}"
            )

            if self.search_turn_direction > 0:
                self.publish_cmd(-0.03, 0.45)
            else:
                self.publish_cmd(-0.03, -0.45)

            self.search_turn_direction *= -1.0
            return

        self.get_logger().info("Searching for target tag: rotating slowly.")
        self.publish_cmd(0.0, 0.25)

    def brain_loop(self):
        if self.startup_counter > 0:
            self.startup_counter -= 1
            self.publish_cmd(0.0, 0.0)
            return

        ret, frame = self.cap.read()
        if not ret:
            self.get_logger().warning("Camera frame not received.")
            self.publish_cmd(0.0, 0.0)
            return

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        target_id = self.get_target_for_state()
        detections = self.detect_tag(gray)
        found_target = self.select_target_detection(detections, target_id)

        if detections:
            detected_ids = [int(d.tag_id) for d in detections]
            self.get_logger().info(f"Detected tag IDs: {detected_ids}")

        self.debug_counter += 1
        if self.debug_counter % 10 == 0:
            self.get_logger().info(
                f"Mission state={self.current_mission_state} | "
                f"target={target_id} | detections={len(detections)} | "
                f"obstacle={self.obstacle_detected} | front={self.min_front_distance:.2f}"
            )

        if found_target is not None:
            self.get_logger().info(f"Target tag detected: {int(found_target.tag_id)}")
            self.execute_homing(found_target)
        else:
            self.get_logger().info("No target tag detected. Continuing mission.")
            self.execute_search_wander()

    def destroy_node(self):
        self.publish_cmd(0.0, 0.0)
        if self.cap.isOpened():
            self.cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MasterAutonomy()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
