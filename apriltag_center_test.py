#!/usr/bin/env python3
"""
AprilTag auto-center test.

Behavior every single frame:
  - Tag not visible       → move forward (searching)
  - Tag visible, off-center (large) → STOP, rotate to face tag
  - Tag visible, off-center (small) → STOP, strafe to center
  - Tag visible, centered           → move forward toward tag
  - Tag distance <= safety stop     → stop, done

Usage: python3 apriltag_center_test.py --tag-id N

Tag IDs:
  1 = station1_bio
  2 = station2_bio
  3 = dock
"""
import sys
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Float32, Int32

# -------------------------------------------------------
# X-axis centering only — Y (up/down) is ignored
# Robot moves forward as long as tag is horizontally centered
# -------------------------------------------------------
CAMERA_CENTER_X  = 320.0
ROTATE_THRESHOLD = 80.0    # pixels — rotate if horizontal error bigger than this
CENTER_TOLERANCE = 30.0    # pixels — move forward if tag is within 30px of X center

# -------------------------------------------------------
# Distances
# -------------------------------------------------------
SAFETY_STOP_DIST = 0.18    # meters — stop when under frame

# -------------------------------------------------------
# Speeds
# -------------------------------------------------------
NAV_SPEED        = 0.90    # forward while searching
SPIN_SPEED       = 0.90    # rotate in place to face tag
STRAFE_SPEED     = 0.90    # strafe to fine-center
APPROACH_SPEED   = 0.90    # forward once centered

# -------------------------------------------------------
# Tag lost hysteresis — ignore brief flickers
# -------------------------------------------------------
LOST_FRAMES_MAX  = 8       # frames without tag before going back to search


class AprilTagCenterTest(Node):
    def __init__(self, tag_id):
        super().__init__('apriltag_center_test')
        self.tag_id = tag_id

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.timer   = self.create_timer(0.1, self.control_loop)

        self.done = False

        self.tag_seen    = False
        self.tag_id_seen = -1
        self.tag_dist    = 999.0
        self.tag_center  = CAMERA_CENTER_X
        self._lost_count = 0

        self.create_subscription(Bool,    '/apriltag/seen',     self.tag_seen_cb,   10)
        self.create_subscription(Int32,   '/apriltag/id',       self.tag_id_cb,     10)
        self.create_subscription(Float32, '/apriltag/distance', self.tag_dist_cb,   10)
        self.create_subscription(Float32, '/apriltag/center_x', self.tag_center_cb, 10)

        self.get_logger().info(f'AprilTag center test started — tag ID {tag_id}')
        self.get_logger().info(
            f'CENTER_TOLERANCE={CENTER_TOLERANCE}px — '
            f'robot only moves forward when tag is within {CENTER_TOLERANCE}px of center')

    def tag_seen_cb(self, msg):   self.tag_seen    = msg.data
    def tag_id_cb(self, msg):     self.tag_id_seen = msg.data
    def tag_dist_cb(self, msg):   self.tag_dist    = msg.data
    def tag_center_cb(self, msg): self.tag_center  = msg.data

    def my_tag_visible(self):
        return self.tag_seen and self.tag_id_seen == self.tag_id

    def control_loop(self):
        if self.done:
            self.cmd_pub.publish(Twist())
            return

        # ── Tag not visible — stay still ─────────────────────
        if not self.my_tag_visible():
            self.cmd_pub.publish(Twist())
            self._lost_count += 1
            self.get_logger().info('[SEARCH] Tag not visible — staying still...')
            return

        self._lost_count = 0

        # ── Tag visible ──────────────────────────────────────
        error_x = self.tag_center - CAMERA_CENTER_X
        cmd     = Twist()

        if abs(error_x) > CENTER_TOLERANCE:
            # Off-center — strafe only, no rotation
            cmd.angular.z = -STRAFE_SPEED if error_x > 0 else STRAFE_SPEED
            self.cmd_pub.publish(cmd)
            self.get_logger().info(
                f'[STRAFE] error_x={error_x:+.0f}px — strafing to center')

        else:
            # Tag is horizontally centered (X axis) — move forward
            # Y position (above/below) does NOT matter
            if self.tag_dist <= SAFETY_STOP_DIST:
                self.cmd_pub.publish(Twist())
                self.get_logger().info('DONE! Robot is under the frame.')
                self.done = True
                return

            cmd.linear.x = APPROACH_SPEED
            self.cmd_pub.publish(cmd)
            self.get_logger().info(
                f'[FORWARD] X centered! error_x={error_x:+.0f}px  dist={self.tag_dist:.2f}m')


def main():
    if '--tag-id' not in sys.argv:
        print('Usage: python3 apriltag_center_test.py --tag-id N')
        print('  Tag IDs: 1=station1_bio  2=station2_bio  3=dock')
        sys.exit(1)

    idx    = sys.argv.index('--tag-id')
    tag_id = int(sys.argv[idx + 1])

    rclpy.init()
    node = AprilTagCenterTest(tag_id)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        print('\nStopped.')
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
