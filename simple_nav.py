#!/usr/bin/env python3
"""
Navigation + AprilTag docking + actuator-triggered backup.
Navigates to coordinate, spins to find tag, centers, approaches under frame.
After actuator sends LOCKED, backs up 100 cm at speed 1.0.

Usage: python3 simple_nav.py <x> <y> [yaw_deg] [--tag-id N]

Tag IDs:
  1 = station1_bio
  2 = station2_bio
  3 = dock
  4 = disposal
  5 = replacement

Examples:
  python3 simple_nav.py -1.3745 -0.5458 175.39 --tag-id 1
  python3 simple_nav.py -1.1712  0.8555 175.35 --tag-id 2
  python3 simple_nav.py -0.0003 -0.0029   0.10 --tag-id 3
"""
import math
import sys
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32, Int32, String
import tf2_ros

# States
NAVIGATING  = 'NAVIGATING'
CREEPING    = 'CREEPING'    # inch forward until tag is visible
SPINNING    = 'SPINNING'
CENTERING   = 'CENTERING'
APPROACHING = 'APPROACHING'
UNDER_FRAME = 'UNDER_FRAME'
BACKING_UP  = 'BACKING_UP'  # after LOCKED received, reverse 100 cm

CAMERA_CENTER_X    = 320.0
CENTER_TOLERANCE   = 15.0   # pixels — tight: ~1cm offset at 0.5m

SLOW_DISTANCE      = 0.50
VERY_SLOW_DISTANCE = 0.30
SAFETY_STOP_DIST   = 0.18   # stop here — robot is under the frame

# Speed range: 0.90 minimum, 1.0 maximum (ESP32 MAX_PWM=180)
SPIN_SPEED         = 1.00
NAV_SPEED          = 1.00
APPROACH_FAST      = 1.00
APPROACH_SLOW      = 1.00
APPROACH_VERY_SLOW = 1.00
CENTER_TURN_SPEED  = 0.90
BACKUP_SPEED       = 1.00   # reverse speed after LOCKED
BACKUP_DISTANCE    = 1.00   # 100 cm


class SimpleNav(Node):
    def __init__(self, target_x, target_y, target_yaw_deg=None, tag_id=None):
        super().__init__('simple_nav')
        self.target_x   = target_x
        self.target_y   = target_y
        self.target_yaw = math.radians(target_yaw_deg) if target_yaw_deg is not None else None
        self.tag_id     = tag_id

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.tf_buffer   = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.timer       = self.create_timer(0.1, self.control_loop)

        self.state = NAVIGATING
        self.done  = False

        # Obstacle detection
        self.obstacle_ahead = False
        self._clear_count   = 0
        self._CLEAR_NEEDED  = 5

        # Centering settle — hold still for 1.5 s (15 ticks) before approaching
        self._center_settled     = 0
        self._CENTER_SETTLE_NEED = 15

        # Approach confirm — must hold centered for 3 ticks before each forward step
        self._approach_confirmed     = 0
        self._APPROACH_CONFIRM_NEED  = 3

        # Actuator state
        self.actuator_locked   = False
        self.backup_start_pos  = None

        # AprilTag data
        self.tag_seen    = False
        self.tag_id_seen = -1
        self.tag_dist    = 999.0
        self.tag_center  = CAMERA_CENTER_X

        qos = rclpy.qos.QoSProfile(
            depth=10,
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT)

        self.create_subscription(LaserScan, '/scan',               self.scan_cb,         qos)
        self.create_subscription(Bool,      '/apriltag/seen',      self.tag_seen_cb,     10)
        self.create_subscription(Int32,     '/apriltag/id',        self.tag_id_cb,       10)
        self.create_subscription(Float32,   '/apriltag/distance',  self.tag_dist_cb,     10)
        self.create_subscription(Float32,   '/apriltag/center_x',  self.tag_center_cb,   10)
        self.create_subscription(String,    '/actuator/raw_line',  self.actuator_raw_cb, 10)

        self.get_logger().info(f'Navigating to ({target_x:.3f}, {target_y:.3f})')
        if tag_id is not None:
            self.get_logger().info(f'Will dock under AprilTag ID {tag_id} on arrival')
        else:
            self.get_logger().info('No docking — will stop at destination.')

    # ---------- Callbacks ----------

    def scan_cb(self, msg: LaserScan):
        # Disable obstacle detection when intentionally approaching the frame
        if self.state in (CREEPING, CENTERING, APPROACHING, UNDER_FRAME):
            self.obstacle_ahead = False
            return

        n = len(msg.ranges)
        front_indices = list(range(n//2 - n//6, n//2 + n//6))
        front_ranges  = [msg.ranges[i] for i in front_indices
                         if msg.range_min < msg.ranges[i] < msg.range_max]
        if not front_ranges:
            return
        blocked = min(front_ranges) < 0.25
        if blocked:
            self._clear_count   = 0
            self.obstacle_ahead = True
        else:
            self._clear_count += 1
            if self._clear_count >= self._CLEAR_NEEDED:
                self.obstacle_ahead = False

    def tag_seen_cb(self, msg):    self.tag_seen    = msg.data
    def tag_id_cb(self, msg):      self.tag_id_seen = msg.data
    def tag_dist_cb(self, msg):    self.tag_dist    = msg.data
    def tag_center_cb(self, msg):  self.tag_center  = msg.data

    def actuator_raw_cb(self, msg: String):
        if msg.data.strip() == 'LOCKED':
            self.get_logger().info('Actuator LOCKED — will back up 100 cm.')
            self.actuator_locked = True

    # ---------- TF ----------

    def get_pose(self):
        try:
            t   = self.tf_buffer.lookup_transform('odom', 'base_link', rclpy.time.Time())
            x   = t.transform.translation.x
            y   = t.transform.translation.y
            q   = t.transform.rotation
            yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
            return x, y, yaw
        except Exception as e:
            self.get_logger().warn(f'Waiting for TF: {e}')
            return None

    # ---------- Main loop ----------

    def control_loop(self):
        if self.done:
            return
        if   self.state == NAVIGATING:  self._navigate()
        elif self.state == CREEPING:    self._creep_forward()
        elif self.state == SPINNING:    self._spin_search()
        elif self.state == CENTERING:   self._center_on_tag()
        elif self.state == APPROACHING: self._approach_tag()
        elif self.state == UNDER_FRAME: self._under_frame()
        elif self.state == BACKING_UP:  self._back_up()

    # ---------- States ----------

    def _navigate(self):
        if self.obstacle_ahead:
            self.cmd_pub.publish(Twist())
            self.get_logger().warn('OBSTACLE — waiting...')
            return

        pose = self.get_pose()
        if pose is None:
            return

        x, y, yaw = pose
        dx       = self.target_x - x
        dy       = self.target_y - y
        distance = math.hypot(dx, dy)

        self.get_logger().info(f'[NAV] pos=({x:.2f},{y:.2f}) dist={distance:.2f}m')

        if distance < 0.25:
            if self.target_yaw is not None:
                yaw_err = math.atan2(math.sin(self.target_yaw - yaw),
                                     math.cos(self.target_yaw - yaw))
                if abs(yaw_err) > 0.1:
                    cmd = Twist()
                    cmd.angular.z = max(-1.0, min(1.0, 1.5 * yaw_err))
                    self.cmd_pub.publish(cmd)
                    return

            self.cmd_pub.publish(Twist())
            self.get_logger().info('REACHED destination!')

            if self.tag_id is not None:
                if self.tag_seen and self.tag_id_seen == self.tag_id:
                    self.get_logger().info(f'Tag ID {self.tag_id} visible — centering...')
                    self.state = CENTERING
                else:
                    self.get_logger().info('Tag not visible — inching forward...')
                    self.state = CREEPING
            else:
                self.done = True
            return

        target_heading = math.atan2(dy, dx)
        heading_error  = math.atan2(math.sin(target_heading - yaw),
                                    math.cos(target_heading - yaw))

        # Scale forward speed by heading alignment: 0 when >90deg off, full when facing target
        heading_factor = max(0.0, 1.0 - abs(heading_error) / (math.pi / 2))
        cmd = Twist()
        cmd.linear.x  = NAV_SPEED * heading_factor
        if abs(heading_error) > 0.08:
            cmd.angular.z = max(-0.8, min(0.8, 0.8 * heading_error))
        self.cmd_pub.publish(cmd)

    def _creep_forward(self):
        # Tag found — move to centering
        if self.tag_seen and self.tag_id_seen == self.tag_id:
            self.get_logger().info(f'Tag ID {self.tag_id} found while creeping! Centering...')
            self.cmd_pub.publish(Twist())
            self.state = CENTERING
            return

        # Too close — something is in the way, switch to spin search
        if self.obstacle_ahead:
            self.cmd_pub.publish(Twist())
            self.get_logger().warn('Obstacle while creeping — switching to spin search...')
            self.state = SPINNING
            return

        cmd = Twist()
        cmd.linear.x = APPROACH_VERY_SLOW
        self.cmd_pub.publish(cmd)
        self.get_logger().info(f'[CREEP] Inching forward to find tag ID {self.tag_id}...')

    def _spin_search(self):
        if self.tag_seen and self.tag_id_seen == self.tag_id:
            self.get_logger().info(f'Tag ID {self.tag_id} found! Centering...')
            self.cmd_pub.publish(Twist())
            self.state = CENTERING
            return

        cmd = Twist()
        cmd.angular.z = SPIN_SPEED
        self.cmd_pub.publish(cmd)
        self.get_logger().info(f'[SPIN] Searching for tag ID {self.tag_id}...')

    def _center_on_tag(self):
        if not self.tag_seen or self.tag_id_seen != self.tag_id:
            self.get_logger().warn('Lost tag — resuming spin...')
            self.state = SPINNING
            return

        error_x = self.tag_center - CAMERA_CENTER_X

        if abs(error_x) <= CENTER_TOLERANCE:
            self.cmd_pub.publish(Twist())
            self._center_settled += 1
            self.get_logger().info(
                f'[CENTER] Centered — holding ({self._center_settled}/{self._CENTER_SETTLE_NEED})...')
            if self._center_settled >= self._CENTER_SETTLE_NEED:
                self.get_logger().info('Settled! Approaching under frame...')
                self._center_settled = 0
                self.state = APPROACHING
            return

        # Tag off-center — rotate slowly to face it directly
        self._center_settled = 0
        cmd = Twist()
        cmd.angular.z = -CENTER_TURN_SPEED if error_x > 0 else CENTER_TURN_SPEED
        self.cmd_pub.publish(cmd)
        self.get_logger().info(f'[CENTER] error_x={error_x:.1f} rotating...')

    def _approach_tag(self):
        if not self.tag_seen or self.tag_id_seen != self.tag_id:
            self.get_logger().warn('Lost tag — recentering...')
            self.cmd_pub.publish(Twist())
            self.state = CENTERING
            return

        # Stop when under the frame
        if self.tag_dist <= SAFETY_STOP_DIST:
            self.cmd_pub.publish(Twist())
            self.state = UNDER_FRAME
            return

        error_x = self.tag_center - CAMERA_CENTER_X

        # Drifted too far — go back to full re-centering via rotation
        if abs(error_x) > CENTER_TOLERANCE * 3:
            self.get_logger().warn(f'[APPROACH] Large drift ({error_x:.1f}px) — re-centering...')
            self.cmd_pub.publish(Twist())
            self._center_settled = 0
            self.state = CENTERING
            return

        # Robot is already facing the tag — drive straight in
        if self.tag_dist <= VERY_SLOW_DISTANCE:
            forward = APPROACH_VERY_SLOW
        elif self.tag_dist <= SLOW_DISTANCE:
            forward = APPROACH_SLOW
        else:
            forward = APPROACH_FAST

        cmd = Twist()
        cmd.linear.x = forward
        self.cmd_pub.publish(cmd)
        self.get_logger().info(f'[APPROACH] Forward — dist={self.tag_dist:.2f}m error_x={error_x:.1f}')

    def _under_frame(self):
        self.cmd_pub.publish(Twist())
        if not self.done:
            self.get_logger().info('UNDER FRAME — waiting for actuator LOCKED signal...')
            self.done = True  # stop other state transitions

        if self.actuator_locked:
            self.actuator_locked  = False
            self.backup_start_pos = None
            self.done             = False
            self.state            = BACKING_UP

    def _back_up(self):
        pose = self.get_pose()
        if pose is None:
            return

        if self.backup_start_pos is None:
            self.backup_start_pos = (pose[0], pose[1])

        dist = math.hypot(pose[0] - self.backup_start_pos[0],
                          pose[1] - self.backup_start_pos[1])

        if dist >= BACKUP_DISTANCE:
            self.cmd_pub.publish(Twist())
            self.get_logger().info(f'Backed up {dist*100:.1f} cm. Done.')
            self.done = True
            return

        cmd = Twist()
        cmd.linear.x = -BACKUP_SPEED
        self.cmd_pub.publish(cmd)
        self.get_logger().info(f'[BACKUP] {dist*100:.1f} cm / 100 cm')


def main():
    if len(sys.argv) < 3:
        print('Usage: python3 simple_nav.py <x> <y> [yaw_deg] [--tag-id N]')
        sys.exit(1)

    target_x = float(sys.argv[1])
    target_y = float(sys.argv[2])
    yaw      = None
    tag_id   = None

    i = 3
    while i < len(sys.argv):
        if sys.argv[i] == '--tag-id' and i + 1 < len(sys.argv):
            tag_id = int(sys.argv[i + 1])
            i += 2
        else:
            yaw = float(sys.argv[i])
            i += 1

    rclpy.init()
    node = SimpleNav(target_x, target_y, yaw, tag_id)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        print('Stopped.')
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
