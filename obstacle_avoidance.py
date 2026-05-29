#!/usr/bin/env python3
"""
RAWI Obstacle Avoidance Node

Monitors LiDAR scan for obstacles in configurable sectors and publishes:
  /obstacle_state  (std_msgs/String) : CLEAR | WARNING | DANGER
  /obstacle_dist   (std_msgs/Float32): min distance in front sector (m)

When DANGER: publishes emergency stop to /cmd_vel (if enabled).

Parameters (ros args):
  stop_dist       float  0.40  — distance (m) to trigger DANGER stop
  warn_dist       float  0.80  — distance (m) to trigger WARNING
  front_angle     float  3.14  — center angle of front sector (rad)
                                 π = LiDAR mounted backwards (default)
                                 0 = LiDAR mounted forwards
  half_width      float  0.70  — half-width of checked sector (rad) ~40°
  enabled         bool   true  — enable/disable emergency stop
"""

import math
import statistics
from collections import deque
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from std_msgs.msg import String, Float32, Bool

# Detection constants — beam-COUNT based (stable on partial obstacles)
# Instead of a percentile/mean distance (which flips when a real object sits on
# the percentile boundary), we count how many beams in the sector are closer
# than the threshold. A genuine obstacle lights up tens of beams; sensor noise
# only a handful — so a simple count separates them cleanly and never flips.
_HITS_FRAC    = 0.04   # an obstacle must occupy ≥ this fraction of sector beams …
_HITS_MIN     = 12     # … and at least this many beams (absolute floor)
_EXIT_FACTOR  = 0.5    # leave a state only when hits drop below FACTOR×threshold
_MED_N        = 5      # temporal median window over the per-frame hit counts
_ENTER_FRAMES = 3      # consecutive frames over threshold before triggering
_EXIT_FRAMES  = 5      # consecutive frames under exit threshold before releasing

# State constants
CLEAR   = 'CLEAR'
WARNING = 'WARNING'
DANGER  = 'DANGER'

class ObstacleAvoidance(Node):

    def __init__(self):
        super().__init__('obstacle_avoidance')

        # Parameters
        self.declare_parameter('stop_dist',   0.60)
        self.declare_parameter('warn_dist',   1.00)
        self.declare_parameter('front_angle', 0.0)         # 0° = robot forward direction in /scan
        self.declare_parameter('half_width',  0.70)      # ~40° each side
        self.declare_parameter('enabled',     True)

        self.stop_dist   = self.get_parameter('stop_dist').value
        self.warn_dist   = self.get_parameter('warn_dist').value
        self.front_angle = self.get_parameter('front_angle').value
        self.half_width  = self.get_parameter('half_width').value
        self.enabled     = self.get_parameter('enabled').value

        qos_be = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST, depth=1)

        # Subscribers
        self.create_subscription(LaserScan, '/scan',             self._scan_cb,    qos_be)
        self.create_subscription(Bool,      '/obstacle_enable',  self._enable_cb,  10)
        self.create_subscription(String,    '/obstacle_params',  self._params_cb,  10)
        # While goal_nav_server is actively navigating, IT owns /cmd_vel and
        # handles obstacles (pause + steer around). We must NOT also publish
        # stops here or the two fight. Track nav state and stand down.
        self.create_subscription(String,    '/nav_status',       self._navstat_cb, 10)
        self._nav_active = False

        # Publishers
        self.state_pub = self.create_publisher(String,  '/obstacle_state', 10)
        self.dist_pub  = self.create_publisher(Float32, '/obstacle_dist',  10)
        self.cmd_pub   = self.create_publisher(Twist,   '/cmd_vel',        10)

        self._state         = CLEAR
        self._stop_count    = 0
        self._STOP_HOLD     = 5          # hold stop cmd for N scans after DANGER clears
        self._dhits_buf     = deque(maxlen=_MED_N)   # median window over danger-hit counts
        self._whits_buf     = deque(maxlen=_MED_N)   # median window over warn-hit counts
        self._enter_cnt     = 0          # consecutive frames over threshold
        self._exit_cnt      = 0          # consecutive frames under exit threshold

        self.get_logger().info(
            f'Obstacle avoidance ready — stop={self.stop_dist}m warn={self.warn_dist}m '
            f'front_angle={math.degrees(self.front_angle):.0f}° '
            f'hits_min={_HITS_MIN} frac={_HITS_FRAC} median={_MED_N} '
            f'enter={_ENTER_FRAMES} exit={_EXIT_FRAMES} '
            f'enabled={self.enabled}')

    # ── Callbacks ─────────────────────────────────────────────────────────────

    def _enable_cb(self, msg: Bool):
        self.enabled = msg.data
        self.get_logger().info(f'Obstacle avoidance {"ENABLED" if self.enabled else "DISABLED"}')

    def _navstat_cb(self, msg: String):
        # Active navigation = any state other than idle/stopped. While active,
        # goal_nav owns /cmd_vel, so we suppress our emergency-stop output.
        s = (msg.data or '').strip().upper()
        self._nav_active = s not in ('', 'IDLE', 'STOPPED', 'REACHED')

    def _params_cb(self, msg: String):
        # Expected format: "stop=0.40,warn=0.80,front=3.14"
        try:
            for part in msg.data.split(','):
                k, v = part.strip().split('=')
                if k == 'stop': self.stop_dist = float(v)
                elif k == 'warn': self.warn_dist = float(v)
                elif k == 'front': self.front_angle = float(v)
            self.get_logger().info(
                f'Params updated — stop={self.stop_dist}m warn={self.warn_dist}m '
                f'front_angle={math.degrees(self.front_angle):.0f}°')
        except Exception as e:
            self.get_logger().warn(f'Bad obstacle_params: {msg.data} — {e}')

    def _scan_cb(self, msg: LaserScan):
        # ── Spatial: count near beams in the front sector ────────────────────
        dhits, whits, total, rep_dist = self._sector_scan(
            msg, self.front_angle, self.half_width)

        # Threshold scales with sector size but never below the absolute floor.
        thresh = max(_HITS_MIN, int(total * _HITS_FRAC))

        # ── Temporal: median over the hit counts (kills spike frames) ────────
        self._dhits_buf.append(dhits)
        self._whits_buf.append(whits)
        dh = statistics.median(self._dhits_buf)
        wh = statistics.median(self._whits_buf)

        # ── State machine with count-hysteresis + frame confirmation ─────────
        new_state = self._update_state(dh, wh, thresh)

        # Publish smoothed state and the representative obstacle distance.
        self.state_pub.publish(String(data=new_state))
        self.dist_pub.publish(
            Float32(data=float(rep_dist) if math.isfinite(rep_dist) else 99.9))

        # Emergency stop on confirmed DANGER (hold for _STOP_HOLD scans after clearing).
        # Suppressed while goal_nav is navigating — it owns /cmd_vel then and does
        # its own pause/steer-around, so publishing stops here would fight it.
        if new_state == DANGER:
            self._stop_count = self._STOP_HOLD
        if self._stop_count > 0:
            if self.enabled and not self._nav_active:
                self.cmd_pub.publish(Twist())
            self._stop_count -= 1
            if new_state != DANGER and self._stop_count == 0:
                d = rep_dist if math.isfinite(rep_dist) else float('inf')
                self.get_logger().info(f'Obstacle cleared (dist={d:.2f}m) — resuming')
        elif new_state == DANGER:
            d = rep_dist if math.isfinite(rep_dist) else float('inf')
            self.get_logger().warn(f'OBSTACLE {d:.2f}m — STOPPING')

    # ── Helpers ───────────────────────────────────────────────────────────────

    def _update_state(self, dhits: float, whits: float, thresh: int) -> str:
        """Hysteretic state machine driven by near-beam COUNTS.

        Enter DANGER  : danger-hits ≥ thresh for _ENTER_FRAMES consecutive frames.
        Leave DANGER  : danger-hits < thresh×_EXIT_FACTOR for _EXIT_FRAMES frames.
        The count gap between enter/exit removes boundary flicker. WARNING uses
        the same threshold on the wider warn-distance hit count.
        """
        exit_thresh = thresh * _EXIT_FACTOR

        if self._state == DANGER:
            if dhits < exit_thresh:
                self._exit_cnt += 1
                if self._exit_cnt >= _EXIT_FRAMES:
                    self._exit_cnt  = 0
                    self._enter_cnt = 0
                    self._state = WARNING if whits >= thresh else CLEAR
            else:
                self._exit_cnt = 0
            return self._state

        # Not currently DANGER → check for entry
        if dhits >= thresh:
            self._enter_cnt += 1
            if self._enter_cnt >= _ENTER_FRAMES:
                self._enter_cnt = 0
                self._state = DANGER
                return self._state
        else:
            self._enter_cnt = 0

        # WARNING / CLEAR with count hysteresis
        if self._state == WARNING:
            self._state = CLEAR if whits < exit_thresh else WARNING
        else:
            self._state = WARNING if whits >= thresh else CLEAR
        return self._state

    def _sector_scan(self, msg: LaserScan, center: float, half: float):
        """Scan the front sector once.

        Returns (danger_hits, warn_hits, total_valid, rep_dist):
          danger_hits — # valid beams closer than stop_dist
          warn_hits   — # valid beams closer than warn_dist
          total_valid — # valid beams in the sector (for the fractional threshold)
          rep_dist    — median distance of the near (< warn_dist) beams, else +inf
                        (a stable "how close is the obstacle" number for display)
        """
        dhits = whits = total = 0
        near = []
        angle = msg.angle_min
        for r in msg.ranges:
            if msg.range_min < r < msg.range_max:
                if abs(self._angle_diff(angle, center)) <= half:
                    total += 1
                    if r < self.warn_dist:
                        whits += 1
                        near.append(r)
                        if r < self.stop_dist:
                            dhits += 1
            angle += msg.angle_increment

        rep_dist = statistics.median(near) if near else float('inf')
        return dhits, whits, total, rep_dist

    @staticmethod
    def _angle_diff(a: float, b: float) -> float:
        """Signed angular difference a-b, normalised to [-π, π]."""
        d = a - b
        while d >  math.pi: d -= 2 * math.pi
        while d < -math.pi: d += 2 * math.pi
        return d


def main():
    rclpy.init()
    node = ObstacleAvoidance()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
