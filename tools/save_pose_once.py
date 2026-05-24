#!/usr/bin/env python3
"""
Save the robot's current map pose as a named frame stop.

Usage (nav stack must be running and robot localized first):
    python3 tools/save_pose_once.py <stop_name>

Example:
    python3 tools/save_pose_once.py station1_bio_stop
    python3 tools/save_pose_once.py dock_stop

The pose is written directly to frame_stops.yaml, replacing the existing
entry if the name already exists.
"""

import math
import sys
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
import tf2_ros


FRAME_STOPS_FILE = Path(__file__).resolve().parents[1] / \
    "src/thesis_nav/thesis_nav/frame_stops.yaml"


def yaw_from_quaternion(qx, qy, qz, qw):
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


class PoseSaver(Node):
    def __init__(self, stop_name):
        super().__init__("save_pose_once")
        self.stop_name = stop_name
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer, self)

    def save(self):
        deadline = time.time() + 5.0
        last_error = None

        while rclpy.ok() and time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.2)
            try:
                tf = self.buffer.lookup_transform("odom", "base_link", rclpy.time.Time())
                t = tf.transform.translation
                q = tf.transform.rotation

                yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
                yaw_deg = math.degrees(yaw)

                FRAME_STOPS_FILE.parent.mkdir(parents=True, exist_ok=True)

                text = FRAME_STOPS_FILE.read_text() if FRAME_STOPS_FILE.exists() else ""

                # Remove existing entry with the same name
                lines = text.splitlines()
                new_lines = []
                skip = False
                for line in lines:
                    if line.startswith(f"{self.stop_name}:"):
                        skip = True
                        continue
                    if skip and line and not line.startswith(" "):
                        skip = False
                    if not skip:
                        new_lines.append(line)

                entry = (
                    f"{self.stop_name}:\n"
                    f"  x: {t.x:.4f}\n"
                    f"  y: {t.y:.4f}\n"
                    f"  yaw_deg: {yaw_deg:.2f}\n"
                )

                base = "\n".join(new_lines).strip()
                FRAME_STOPS_FILE.write_text((base + "\n" + entry).lstrip())

                print(f"Saved: {self.stop_name}")
                print(f"  x={t.x:.4f}  y={t.y:.4f}  yaw_deg={yaw_deg:.2f}")
                print(f"  File: {FRAME_STOPS_FILE}")
                return True

            except Exception as e:
                last_error = e

        print(f"ERROR: Could not read map -> base_link transform for '{self.stop_name}'.")
        print("Make sure the nav stack is running and RF2O is publishing (ros2 topic hz /odom_rf2o).")
        if last_error:
            print(f"Last error: {last_error}")
        return False


def main():
    if len(sys.argv) < 2:
        print("Usage: python3 tools/save_pose_once.py STOP_NAME")
        print("Example: python3 tools/save_pose_once.py station1_bio_stop")
        sys.exit(1)

    stop_name = sys.argv[1]

    rclpy.init()
    node = PoseSaver(stop_name)
    ok = node.save()
    node.destroy_node()
    rclpy.shutdown()

    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
