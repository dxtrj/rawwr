#!/usr/bin/env python3

import math
from enum import Enum

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Int32, String
from pyapriltags import Detector


# ------------------------------------------------------------
# TESTING
# ------------------------------------------------------------
TEST_TARGET_ID = None
TEST_MODE = TEST_TARGET_ID is not None


# ------------------------------------------------------------
# TAG / WAYPOINT MAPS
# ------------------------------------------------------------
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

TAG_TO_WAYPOINT = {
    0: "station_1_biodegradable",
    1: "station_1_recyclable",
    2: "station_2_biodegradable",
    3: "station_2_recyclable",
    4: "dock",
    5: "disposal_biodegradable",
    6: "disposal_recyclable",
    10: "replace_station_1_biodegradable",
    11: "replace_station_1_recyclable",
    12: "replace_station_2_biodegradable",
    13: "replace_station_2_recyclable",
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


# ------------------------------------------------------------
# MISSION STATES
# ------------------------------------------------------------
class MissionState(Enum):
    IDLE_AT_DOCK = "IDLE_AT_DOCK"

    NAVIGATE_TO_FULL_BIN_AREA = "NAVIGATE_TO_FULL_BIN_AREA"
    HOME_TO_FULL_BIN_TAG = "HOME_TO_FULL_BIN_TAG"
    WAIT_PICKUP = "WAIT_PICKUP"

    NAVIGATE_TO_DISPOSAL_AREA = "NAVIGATE_TO_DISPOSAL_AREA"
    HOME_TO_DISPOSAL_TAG = "HOME_TO_DISPOSAL_TAG"
    WAIT_DISPOSAL = "WAIT_DISPOSAL"

    NAVIGATE_TO_REPLACEMENT_AREA = "NAVIGATE_TO_REPLACEMENT_AREA"
    HOME_TO_REPLACEMENT_TAG = "HOME_TO_REPLACEMENT_TAG"
    WAIT_REPLACEMENT_PICKUP = "WAIT_REPLACEMENT_PICKUP"

    NAVIGATE_TO_STATION_AREA = "NAVIGATE_TO_STATION_AREA"
    HOME_TO_STATION_TAG = "HOME_TO_STATION_TAG"
    WAIT_INSTALL = "WAIT_INSTALL"

    NAVIGATE_TO_DOCK_AREA = "NAVIGATE_TO_DOCK_AREA"
    HOME_TO_DOCK_TAG = "HOME_TO_DOCK_TAG"


class MasterAutonomy(Node):
    def __init__(self):
        super().__init__('master_autonomy')

        # --------------------------------------------------------
        # CONFIG
        # --------------------------------------------------------
        self.front_obstacle_threshold = 0.35
        self.front_resume_threshold = 0.38
        self.front_ignore_distance = 0.20
        self.front_sector_samples = 35

        self.tag_reached_distance_m = 0.40
        self.homing_turn_deadband_px = 80
        self.startup_hold_cycles = 20

        self.search_turn_speed = 0.12
        self.homing_forward_speed = 0.07
        self.homing_turn_speed = 0.30
        self.avoid_reverse_speed = -0.03
        self.avoid_turn_speed = 0.45

        self.actuator_timeout_sec = 20.0
        self.navigation_timeout_sec = 60.0

        # --------------------------------------------------------
        # PUB / SUB
        # --------------------------------------------------------
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)

        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data
        )

        self.bin_full_sub = self.create_subscription(
            Int32,
            '/bin_full_event',
            self.bin_full_callback,
            10
        )

        self.actuator_cmd_pub = self.create_publisher(
            String,
            '/actuator_command',
            10
        )

        self.actuator_status_sub = self.create_subscription(
            String,
            '/actuator_status',
            self.actuator_status_callback,
            10
        )

        # Placeholder EasyNav / navigation integration topics
        self.nav_goal_pub = self.create_publisher(
            String,
            '/navigation_goal',
            10
        )

        self.nav_result_sub = self.create_subscription(
            String,
            '/navigation_result',
            self.navigation_result_callback,
            10
        )

        # --------------------------------------------------------
        # APRILTAG / CAMERA
        # --------------------------------------------------------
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

        # --------------------------------------------------------
        # STATE
        # --------------------------------------------------------
        self.state = MissionState.IDLE_AT_DOCK

        self.current_target_tag = TEST_TARGET_ID if TEST_MODE else 4
        self.current_goal_waypoint = TAG_TO_WAYPOINT.get(self.current_target_tag)

        self.requested_full_station = None
        self.last_serviced_station = None

        self.obstacle_detected = False
        self.min_front_distance = float('inf')

        self.last_detected_tag_ids = []
        self.last_detected_tag = None
        self.search_turn_direction = 1.0
        self.startup_counter = self.startup_hold_cycles
        self.debug_counter = 0

        # Actuator tracking
        self.waiting_for_actuator = False
        self.last_actuator_command = None
        self.actuator_command_sent = False
        self.actuator_wait_start = None

        # Navigation tracking
        self.navigation_active = False
        self.navigation_goal_sent = False
        self.navigation_wait_start = None
        self.last_navigation_goal = None

        self.timer = self.create_timer(0.1, self.brain_loop)

        self.get_logger().info("Master autonomy brain started.")
        if TEST_MODE:
            self.get_logger().info(f"TEST MODE active. Forced target tag: {TEST_TARGET_ID}")

    # --------------------------------------------------------
    # BASIC HELPERS
    # --------------------------------------------------------
    def publish_cmd(self, linear_x: float, angular_z: float):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = float(linear_x)
        msg.twist.angular.z = float(angular_z)
        self.cmd_pub.publish(msg)

    def stop_robot(self):
        self.publish_cmd(0.0, 0.0)

    def change_state(self, new_state: MissionState):
        old_state = self.state
        self.state = new_state
        self.get_logger().info(f"STATE CHANGED: {old_state.value} -> {new_state.value}")

    def now_sec(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def tag_name(self, tag_id):
        if tag_id is None:
            return "NONE"
        return TAG_ROLE_MAP.get(tag_id, f"UNKNOWN_TAG_{tag_id}")

    def set_navigation_goal_from_tag(self, tag_id: int):
        waypoint = TAG_TO_WAYPOINT.get(tag_id)
        if waypoint is None:
            self.get_logger().warning(f"No waypoint mapped for tag {tag_id}")
            return

        if self.current_goal_waypoint != waypoint:
            self.current_goal_waypoint = waypoint
            self.get_logger().info(
                f"Navigation goal set from tag {tag_id} -> {self.current_goal_waypoint}"
            )

    def reset_navigation_tracking(self):
        self.navigation_active = False
        self.navigation_goal_sent = False
        self.navigation_wait_start = None
        self.last_navigation_goal = None

    def reset_actuator_tracking(self):
        self.waiting_for_actuator = False
        self.last_actuator_command = None
        self.actuator_command_sent = False
        self.actuator_wait_start = None

    # --------------------------------------------------------
    # EASYNAV / NAVIGATION PLACEHOLDERS
    # --------------------------------------------------------
    def send_navigation_goal_once(self, waypoint_name: str):
        if waypoint_name is None:
            self.get_logger().warning("Cannot send navigation goal: waypoint is None")
            return

        if self.navigation_goal_sent and self.last_navigation_goal == waypoint_name:
            return

        msg = String()
        msg.data = waypoint_name
        self.nav_goal_pub.publish(msg)

        self.navigation_active = True
        self.navigation_goal_sent = True
        self.navigation_wait_start = self.now_sec()
        self.last_navigation_goal = waypoint_name

        self.get_logger().info(f"Navigation goal published: {waypoint_name}")

    def cancel_navigation_goal(self):
        if not self.navigation_active:
            return
        self.get_logger().info("Cancelling navigation goal (placeholder).")
        self.reset_navigation_tracking()

    def navigation_timeout_expired(self) -> bool:
        if not self.navigation_active or self.navigation_wait_start is None:
            return False
        return (self.now_sec() - self.navigation_wait_start) > self.navigation_timeout_sec

    def navigation_result_callback(self, msg: String):
        status = msg.data.strip().lower()
        if not status:
            return

        self.get_logger().info(f"Navigation result received: {status}")

        if not self.navigation_active:
            return

        if status in ("failed", "cancelled"):
            self.get_logger().warning("Navigation failed/cancelled.")
            self.stop_robot()
            self.reset_navigation_tracking()
            self.abort_and_return_to_idle()
            return

        if status in ("reached", "near_goal"):
            self.get_logger().info("Navigation stage complete. Switching to homing.")
            self.stop_robot()
            self.reset_navigation_tracking()
            self.advance_from_navigation_to_homing()

    def advance_from_navigation_to_homing(self):
        if self.state == MissionState.NAVIGATE_TO_FULL_BIN_AREA:
            self.change_state(MissionState.HOME_TO_FULL_BIN_TAG)
        elif self.state == MissionState.NAVIGATE_TO_DISPOSAL_AREA:
            self.change_state(MissionState.HOME_TO_DISPOSAL_TAG)
        elif self.state == MissionState.NAVIGATE_TO_REPLACEMENT_AREA:
            self.change_state(MissionState.HOME_TO_REPLACEMENT_TAG)
        elif self.state == MissionState.NAVIGATE_TO_STATION_AREA:
            self.change_state(MissionState.HOME_TO_STATION_TAG)
        elif self.state == MissionState.NAVIGATE_TO_DOCK_AREA:
            self.change_state(MissionState.HOME_TO_DOCK_TAG)

    # --------------------------------------------------------
    # MISSION INPUT
    # --------------------------------------------------------
    def bin_full_callback(self, msg: Int32):
        if TEST_MODE:
            return

        station_tag = int(msg.data)

        if station_tag not in [0, 1, 2, 3]:
            self.get_logger().warning(f"Ignoring invalid full-bin station tag: {station_tag}")
            return

        if self.state not in [MissionState.IDLE_AT_DOCK, MissionState.HOME_TO_DOCK_TAG]:
            self.get_logger().info(
                f"Robot busy. Ignoring new bin-full request for station {station_tag}."
            )
            return

        # Interrupt idle dock behavior immediately
        self.stop_robot()
        self.cancel_navigation_goal()
        self.reset_navigation_tracking()

        self.requested_full_station = station_tag
        self.current_target_tag = station_tag
        self.set_navigation_goal_from_tag(station_tag)

        self.change_state(MissionState.NAVIGATE_TO_FULL_BIN_AREA)
        self.get_logger().info(
            f"Received bin-full event for tag {station_tag} ({self.tag_name(station_tag)})."
        )

    # --------------------------------------------------------
    # ACTUATOR / ESP32
    # --------------------------------------------------------
    def actuator_status_callback(self, msg: String):
        status = msg.data.strip().lower()
        if not status:
            return

        self.get_logger().info(f"Actuator status received: {status}")

        if not self.waiting_for_actuator:
            return

        if status == "failed":
            self.get_logger().warning("Actuator reported failure. Stopping mission.")
            self.abort_and_return_to_idle()
            return

        if self.state == MissionState.WAIT_PICKUP and status == "pickup_done":
            self.reset_actuator_tracking()
            self.current_target_tag = DISPOSAL_MAP.get(self.last_serviced_station)
            self.set_navigation_goal_from_tag(self.current_target_tag)
            self.change_state(MissionState.NAVIGATE_TO_DISPOSAL_AREA)
            return

        if self.state == MissionState.WAIT_DISPOSAL and status == "disposal_done":
            self.reset_actuator_tracking()
            self.current_target_tag = REPLACEMENT_MAP.get(self.last_serviced_station)
            self.set_navigation_goal_from_tag(self.current_target_tag)
            self.change_state(MissionState.NAVIGATE_TO_REPLACEMENT_AREA)
            return

        if self.state == MissionState.WAIT_REPLACEMENT_PICKUP and status == "replacement_pickup_done":
            self.reset_actuator_tracking()
            self.current_target_tag = self.last_serviced_station
            self.set_navigation_goal_from_tag(self.current_target_tag)
            self.change_state(MissionState.NAVIGATE_TO_STATION_AREA)
            return

        if self.state == MissionState.WAIT_INSTALL and status == "install_done":
            self.reset_actuator_tracking()
            self.current_target_tag = 4
            self.set_navigation_goal_from_tag(self.current_target_tag)
            self.change_state(MissionState.NAVIGATE_TO_DOCK_AREA)
            return

    def send_actuator_command_once(self, command: str):
        if self.actuator_command_sent and self.last_actuator_command == command:
            return

        msg = String()
        msg.data = command
        self.actuator_cmd_pub.publish(msg)

        self.last_actuator_command = command
        self.actuator_command_sent = True
        self.waiting_for_actuator = True
        self.actuator_wait_start = self.now_sec()

        self.get_logger().info(f"Actuator command sent: {command}")

    def actuator_timeout_expired(self) -> bool:
        if not self.waiting_for_actuator or self.actuator_wait_start is None:
            return False
        return (self.now_sec() - self.actuator_wait_start) > self.actuator_timeout_sec

    # --------------------------------------------------------
    # RECOVERY / RESET
    # --------------------------------------------------------
    def abort_and_return_to_idle(self):
        self.stop_robot()
        self.reset_navigation_tracking()
        self.reset_actuator_tracking()

        self.requested_full_station = None
        self.last_serviced_station = None
        self.current_target_tag = 4 if not TEST_MODE else TEST_TARGET_ID
        self.current_goal_waypoint = TAG_TO_WAYPOINT.get(self.current_target_tag)

        if TEST_MODE:
            self.change_state(MissionState.HOME_TO_DOCK_TAG)
        else:
            self.change_state(MissionState.IDLE_AT_DOCK)

    # --------------------------------------------------------
    # LIDAR
    # --------------------------------------------------------
    def scan_callback(self, msg: LaserScan):
        if not msg.ranges:
            self.min_front_distance = float('inf')
            self.obstacle_detected = False
            return

        front_ranges = list(msg.ranges[0:self.front_sector_samples]) + \
                       list(msg.ranges[-self.front_sector_samples:])

        valid_ranges = [
            r for r in front_ranges
            if math.isfinite(r) and self.front_ignore_distance < r < 10.0
        ]

        if valid_ranges:
            self.min_front_distance = min(valid_ranges)

            if self.obstacle_detected:
                self.obstacle_detected = self.min_front_distance < self.front_resume_threshold
            else:
                self.obstacle_detected = self.min_front_distance < self.front_obstacle_threshold
        else:
            self.min_front_distance = float('inf')
            self.obstacle_detected = False

    # --------------------------------------------------------
    # APRILTAG
    # --------------------------------------------------------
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

    def get_detection_distance(self, detection) -> float:
        if hasattr(detection, 'pose_t') and detection.pose_t is not None:
            try:
                return float(detection.pose_t[2][0])
            except (TypeError, IndexError, ValueError):
                return 999.0
        return 999.0

    def select_target_detection(self, detections, target_id):
        if not detections or target_id is None:
            return None

        candidates = []
        for d in detections:
            tag_id = int(d.tag_id)
            if tag_id == target_id:
                candidates.append(d)

        if not candidates:
            return None

        def score(det):
            z_m = self.get_detection_distance(det)
            center_error = abs(float(det.center[0]) - self.cx)
            return (z_m, center_error)

        return min(candidates, key=score)

    def get_target_for_state(self):
        if TEST_MODE:
            return TEST_TARGET_ID
        return self.current_target_tag

    # --------------------------------------------------------
    # STATE ADVANCE
    # --------------------------------------------------------
    def on_target_reached(self, reached_tag: int):
        self.last_detected_tag = reached_tag

        if TEST_MODE:
            self.get_logger().info(
                f"TEST MODE: reached tag {reached_tag}. Holding position."
            )
            self.stop_robot()
            return

        if self.state == MissionState.HOME_TO_FULL_BIN_TAG:
            self.last_serviced_station = reached_tag
            self.change_state(MissionState.WAIT_PICKUP)
            return

        if self.state == MissionState.HOME_TO_DISPOSAL_TAG:
            self.change_state(MissionState.WAIT_DISPOSAL)
            return

        if self.state == MissionState.HOME_TO_REPLACEMENT_TAG:
            self.change_state(MissionState.WAIT_REPLACEMENT_PICKUP)
            return

        if self.state == MissionState.HOME_TO_STATION_TAG:
            self.change_state(MissionState.WAIT_INSTALL)
            return

        if self.state == MissionState.HOME_TO_DOCK_TAG:
            self.get_logger().info("Mission complete. Robot is back at dock.")
            self.requested_full_station = None
            self.last_serviced_station = None
            self.current_target_tag = 4
            self.current_goal_waypoint = TAG_TO_WAYPOINT.get(4)
            self.change_state(MissionState.IDLE_AT_DOCK)

    # --------------------------------------------------------
    # HOMING BEHAVIOR
    # --------------------------------------------------------
    def execute_homing(self, detection):
        tag_id = int(detection.tag_id)
        center_x = float(detection.center[0])
        z_m = self.get_detection_distance(detection)

        self.get_logger().info(
            f"Homing to tag {tag_id} ({self.tag_name(tag_id)}) | "
            f"waypoint={self.current_goal_waypoint} | "
            f"center_x={center_x:.1f} | distance={z_m:.2f} m"
        )

        if self.obstacle_detected and self.min_front_distance < min(self.front_obstacle_threshold, z_m - 0.15):
            self.get_logger().info(
                f"Obstacle during homing | front distance={self.min_front_distance:.2f}"
            )
            if center_x < self.cx:
                self.publish_cmd(self.avoid_reverse_speed, -self.avoid_turn_speed)
            else:
                self.publish_cmd(self.avoid_reverse_speed, self.avoid_turn_speed)
            return

        if z_m < self.tag_reached_distance_m:
            self.stop_robot()
            self.get_logger().info(f"Reached target tag {tag_id}")
            self.on_target_reached(tag_id)
            return

        if center_x < (self.cx - self.homing_turn_deadband_px):
            self.get_logger().info("Homing: TAG LEFT -> TURN LEFT")
            self.publish_cmd(0.04, self.homing_turn_speed)
        elif center_x > (self.cx + self.homing_turn_deadband_px):
            self.get_logger().info("Homing: TAG RIGHT -> TURN RIGHT")
            self.publish_cmd(0.04, -self.homing_turn_speed)
        else:
            self.get_logger().info("Homing: TAG CENTERED -> MOVE FORWARD")
            self.publish_cmd(self.homing_forward_speed, 0.0)

    def execute_search_wander(self):
        if self.obstacle_detected:
            self.get_logger().info(
                f"Obstacle detected while searching | front distance={self.min_front_distance:.2f}"
            )
            if self.search_turn_direction > 0:
                self.publish_cmd(self.avoid_reverse_speed, self.avoid_turn_speed)
            else:
                self.publish_cmd(self.avoid_reverse_speed, -self.avoid_turn_speed)
            self.search_turn_direction *= -1.0
            return

        self.get_logger().info(
            f"Searching for target tag: rotating slowly | goal={self.current_goal_waypoint}"
        )
        self.publish_cmd(0.0, self.search_turn_speed)

    # --------------------------------------------------------
    # WAIT STATE HANDLING
    # --------------------------------------------------------
    def handle_wait_state(self):
        self.stop_robot()

        if self.actuator_timeout_expired():
            self.get_logger().warning("Actuator timeout expired.")
            self.abort_and_return_to_idle()
            return

        if self.state == MissionState.WAIT_PICKUP:
            self.send_actuator_command_once("pickup_full_bin")
        elif self.state == MissionState.WAIT_DISPOSAL:
            self.send_actuator_command_once("drop_bin_at_disposal")
        elif self.state == MissionState.WAIT_REPLACEMENT_PICKUP:
            self.send_actuator_command_once("pickup_replacement_bin")
        elif self.state == MissionState.WAIT_INSTALL:
            self.send_actuator_command_once("install_replacement_bin")

    # --------------------------------------------------------
    # NAVIGATION STATE HANDLING
    # --------------------------------------------------------
    def handle_navigation_state(self):
        self.stop_robot()

        if self.current_goal_waypoint is None:
            self.get_logger().warning("No current goal waypoint in navigation state.")
            self.abort_and_return_to_idle()
            return

        if self.navigation_timeout_expired():
            self.get_logger().warning("Navigation timeout expired.")
            self.abort_and_return_to_idle()
            return

        self.send_navigation_goal_once(self.current_goal_waypoint)

    # --------------------------------------------------------
    # STATE TYPE CHECKS
    # --------------------------------------------------------
    def in_homing_state(self) -> bool:
        return self.state in {
            MissionState.HOME_TO_FULL_BIN_TAG,
            MissionState.HOME_TO_DISPOSAL_TAG,
            MissionState.HOME_TO_REPLACEMENT_TAG,
            MissionState.HOME_TO_STATION_TAG,
            MissionState.HOME_TO_DOCK_TAG,
        }

    def in_navigation_state(self) -> bool:
        return self.state in {
            MissionState.NAVIGATE_TO_FULL_BIN_AREA,
            MissionState.NAVIGATE_TO_DISPOSAL_AREA,
            MissionState.NAVIGATE_TO_REPLACEMENT_AREA,
            MissionState.NAVIGATE_TO_STATION_AREA,
            MissionState.NAVIGATE_TO_DOCK_AREA,
        }

    def in_wait_state(self) -> bool:
        return self.state in {
            MissionState.WAIT_PICKUP,
            MissionState.WAIT_DISPOSAL,
            MissionState.WAIT_REPLACEMENT_PICKUP,
            MissionState.WAIT_INSTALL,
        }

    # --------------------------------------------------------
    # MAIN LOOP
    # --------------------------------------------------------
    def brain_loop(self):
        if self.startup_counter > 0:
            self.startup_counter -= 1
            self.stop_robot()
            return

        if self.in_wait_state():
            self.handle_wait_state()
            return

        if self.in_navigation_state():
            self.handle_navigation_state()
            return

        ret, frame = self.cap.read()
        if not ret:
            self.get_logger().warning("Camera frame not received.")
            self.stop_robot()
            return

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        target_id = self.get_target_for_state()
        detections = self.detect_tag(gray)
        self.last_detected_tag_ids = [int(d.tag_id) for d in detections] if detections else []

        found_target = self.select_target_detection(detections, target_id)

        if detections:
            self.get_logger().info(f"Detected tag IDs: {self.last_detected_tag_ids}")

        self.debug_counter += 1
        if self.debug_counter % 10 == 0:
            self.get_logger().info(
                f"Mission state={self.state.value} | "
                f"target={target_id} | goal={self.current_goal_waypoint} | "
                f"detections={len(detections)} | "
                f"obstacle={self.obstacle_detected} | front={self.min_front_distance:.2f} | "
                f"nav_active={self.navigation_active} | wait_actuator={self.waiting_for_actuator}"
            )

        if self.state == MissionState.IDLE_AT_DOCK and not TEST_MODE:
            self.current_target_tag = 4
            self.current_goal_waypoint = TAG_TO_WAYPOINT.get(4)

            found_dock = self.select_target_detection(detections, 4)

            if found_dock is not None:
                self.get_logger().info("Dock tag detected while idle. Homing to dock.")
                self.state = MissionState.HOME_TO_DOCK_TAG
                self.execute_homing(found_dock)
            else:
                self.get_logger().info("Idle at dock: no dock tag detected. Holding/searching slowly.")
                self.execute_search_wander()
            return

        if self.in_homing_state():
            if found_target is not None:
                self.last_detected_tag = int(found_target.tag_id)
                self.set_navigation_goal_from_tag(self.last_detected_tag)
                self.get_logger().info(
                    f"Target tag selected for homing: {int(found_target.tag_id)}"
                )
                self.execute_homing(found_target)
            else:
                self.get_logger().info("No target tag detected. Continuing mission.")
                self.execute_search_wander()
            return

        if TEST_MODE:
            if found_target is not None:
                self.last_detected_tag = int(found_target.tag_id)
                self.set_navigation_goal_from_tag(self.last_detected_tag)
                self.get_logger().info(
                    f"Target tag selected for homing: {int(found_target.tag_id)}"
                )
                self.execute_homing(found_target)
            else:
                self.get_logger().info("No target tag detected. Continuing mission.")
                self.execute_search_wander()

    def destroy_node(self):
        self.stop_robot()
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
