#!/usr/bin/env python3

import math
import sys
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
import tf2_ros


SAVE_FILE = Path.home() / "thesis_ws" / "maps" / "rplidar_rf2o_station_poses.yaml"


def yaw_from_quaternion(qx, qy, qz, qw):
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


class PoseSaver(Node):
    def __init__(self, pose_name):
        super().__init__("save_pose_once")
        self.pose_name = pose_name
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer, self)

    def save(self):
        deadline = time.time() + 5.0

        while rclpy.ok() and time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.2)
            try:
                tf = self.buffer.lookup_transform("map", "base_link", rclpy.time.Time())
                t = tf.transform.translation
                q = tf.transform.rotation

                yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
                yaw_deg = math.degrees(yaw)

                SAVE_FILE.parent.mkdir(parents=True, exist_ok=True)

                text = ""
                if SAVE_FILE.exists():
                    text = SAVE_FILE.read_text()

                # Remove old entry with same name if it exists
                lines = text.splitlines()
                new_lines = []
                skip = False
                for line in lines:
                    if line.startswith(f"{self.pose_name}:"):
                        skip = True
                        continue
                    if skip and line and not line.startswith(" "):
                        skip = False
                    if not skip:
                        new_lines.append(line)

                entry = f"""
{self.pose_name}:
  x: {t.x:.4f}
  y: {t.y:.4f}
  yaw: {yaw:.4f}
  yaw_deg: {yaw_deg:.2f}
  qz: {q.z:.6f}
  qw: {q.w:.6f}
"""

                final_text = "\n".join(new_lines).strip() + "\n" + entry
                SAVE_FILE.write_text(final_text.strip() + "\n")

                print(f"Saved pose: {self.pose_name}")
                print(f"x={t.x:.4f}, y={t.y:.4f}, yaw={yaw:.4f}, yaw_deg={yaw_deg:.2f}")
                print(f"File: {SAVE_FILE}")
                return True

            except Exception as e:
                last_error = e

        print(f"Failed to save pose: {self.pose_name}")
        print("Could not read transform map → base_link.")
        print(f"Last error: {last_error}")
        return False


def main():
    if len(sys.argv) < 2:
        print("Usage: python3 save_pose_once.py POSE_NAME")
        sys.exit(1)

    pose_name = sys.argv[1]

    rclpy.init()
    node = PoseSaver(pose_name)
    ok = node.save()
    node.destroy_node()
    rclpy.shutdown()

    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
