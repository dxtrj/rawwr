import cv2
import rclpy
from rclpy.node import Node
from pyapriltags import Detector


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

WAYPOINTS = {
    "station_1_biodegradable": {"x": 1.0, "y": 2.0, "yaw": 0.0},
    "station_1_recyclable": {"x": 1.5, "y": 2.0, "yaw": 0.0},
    "station_2_biodegradable": {"x": 3.0, "y": 4.0, "yaw": 1.57},
    "station_2_recyclable": {"x": 3.5, "y": 4.0, "yaw": 1.57},
    "dock": {"x": 0.0, "y": 0.0, "yaw": 0.0},
    "disposal_biodegradable": {"x": 5.0, "y": 1.0, "yaw": 3.14},
    "disposal_recyclable": {"x": 5.5, "y": 1.0, "yaw": 3.14},
    "replace_station_1_biodegradable": {"x": 2.0, "y": 1.0, "yaw": 0.0},
    "replace_station_1_recyclable": {"x": 2.5, "y": 1.0, "yaw": 0.0},
    "replace_station_2_biodegradable": {"x": 4.0, "y": 3.0, "yaw": 1.57},
    "replace_station_2_recyclable": {"x": 4.5, "y": 3.0, "yaw": 1.57},
}


class MasterAutonomyEasyNav(Node):
    def __init__(self):
        super().__init__('master_autonomy_easynav')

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

        self.current_goal_waypoint = None
        self.current_goal_pose = None
        self.last_detected_tag = None
        self.navigation_active = False
        self.debug_counter = 0

        self.timer = self.create_timer(0.1, self.brain_loop)

        self.get_logger().info("Master autonomy EasyNav stage started.")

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

    def set_navigation_goal(self, tag_id):
        if tag_id in TAG_TO_WAYPOINT:
            waypoint_name = TAG_TO_WAYPOINT[tag_id]

            if waypoint_name in WAYPOINTS:
                waypoint_goal = WAYPOINTS[waypoint_name]

                if self.current_goal_waypoint != waypoint_name:
                    self.current_goal_waypoint = waypoint_name
                    self.current_goal_pose = waypoint_goal
                    self.navigation_active = True

                    self.get_logger().info(
                        f"Navigation goal set from tag {tag_id} -> {self.current_goal_waypoint}"
                    )
                    self.get_logger().info(
                        f"EasyNav goal coordinates: x={waypoint_goal['x']}, y={waypoint_goal['y']}, yaw={waypoint_goal['yaw']}"
                    )
                else:
                    self.get_logger().info(
                        f"Navigation goal already active -> {self.current_goal_waypoint}"
                    )

    def simulate_navigation_step(self):
        if (
            self.navigation_active
            and self.current_goal_waypoint is not None
            and self.current_goal_pose is not None
        ):
            self.get_logger().info(
                f"EasyNav would now navigate toward: {self.current_goal_waypoint} "
                f"(x={self.current_goal_pose['x']}, "
                f"y={self.current_goal_pose['y']}, "
                f"yaw={self.current_goal_pose['yaw']})"
            )

    def brain_loop(self):
        ret, frame = self.cap.read()
        if not ret:
            self.get_logger().warning("Camera frame not received.")
            return

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        detections = self.detect_tag(gray)

        self.debug_counter += 1

        if detections:
            detected_ids = [int(d.tag_id) for d in detections]
            self.get_logger().info(f"Detected tag IDs: {detected_ids}")

            for d in detections:
                tag_id = int(d.tag_id)

                if tag_id in TAG_TO_WAYPOINT:
                    self.last_detected_tag = tag_id
                    waypoint = TAG_TO_WAYPOINT[tag_id]
                    self.get_logger().info(
                        f"Detected target tag {tag_id} -> mapped waypoint: {waypoint}"
                    )
                    self.set_navigation_goal(tag_id)
                    break
                else:
                    self.get_logger().info(
                        f"Detected tag {tag_id}, but no waypoint is mapped to it."
                    )
        else:
            if self.debug_counter % 10 == 0:
                self.get_logger().info("No AprilTag detected.")

        self.simulate_navigation_step()

        if self.debug_counter % 10 == 0:
            self.get_logger().info(
                f"Current navigation goal: {self.current_goal_waypoint}"
            )

    def destroy_node(self):
        if self.cap.isOpened():
            self.cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MasterAutonomyEasyNav()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
