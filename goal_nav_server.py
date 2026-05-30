#!/usr/bin/env python3
"""
Persistent navigation server.

Subscribes to /goal_pose (geometry_msgs/PoseStamped) and drives the robot
to the target using the full docking state machine from simple_nav.py.
Publishes the current state to /nav_status (std_msgs/String).

Differences from simple_nav.py:
  - Never exits — stays running and waits for the next /goal_pose message.
  - Uses the map frame for navigation (compatible with SLAM Toolbox localization).
  - A new goal arriving mid-navigation immediately cancels the current goal.
  - Tag ID is encoded in the goal's header.frame_id as "tag:<N>" by the dashboard.

Run once at startup and leave running:
  python3 goal_nav_server.py
"""
import math
import statistics
from collections import deque
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32, Int32, String
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
import tf2_ros

# Navigation speeds (multiplied by nav_speed at runtime)
_NAV_SPEED_DEFAULT = 0.50   # default until dashboard sets it

# Navigation states
IDLE             = 'IDLE'
NAVIGATING       = 'NAVIGATING'
ARRIVED_PAUSE    = 'ARRIVED_PAUSE'  # reached point: settle, then look for the tag
CREEPING         = 'CREEPING'
SPINNING         = 'SPINNING'
CENTERING        = 'CENTERING'
APPROACHING      = 'APPROACHING'
UNDER_FRAME      = 'UNDER_FRAME'
BACKING_UP       = 'BACKING_UP'
OBSTACLE_WAIT    = 'OBSTACLE_WAIT'    # stopped, counting down before recovery
OBSTACLE_REVERSE = 'OBSTACLE_REVERSE' # backing away from obstacle
OBSTACLE_RECOVER = 'OBSTACLE_RECOVER' # turning + driving to open gap

_OBS_WAIT_DEFAULT = 2.0   # seconds to pause before steering around the obstacle

# Docking geometry
CAMERA_CENTER_X    = 320.0
CENTER_TOLERANCE   = 15.0   # pixels
SLOW_DISTANCE      = 0.50   # m
VERY_SLOW_DISTANCE = 0.30   # m
SAFETY_STOP_DIST   = 0.18   # m — robot is under the frame

# Speeds (0.0–1.0, mapped to PWM by the motor bridge)
NAV_SPEED          = 1.00
SPIN_SPEED         = 1.00
APPROACH_FAST      = 1.00
APPROACH_SLOW      = 1.00
APPROACH_VERY_SLOW = 1.00
CENTER_TURN_SPEED  = 0.90
BACKUP_SPEED       = 1.00
BACKUP_DISTANCE    = 1.00   # m

# Centering/approach thresholds
CENTER_SETTLE_NEED  = 15    # ticks (1.5 s at 10 Hz)
APPROACH_CONFIRM_NEED = 3   # ticks


class GoalNavServer(Node):
    def __init__(self):
        super().__init__('goal_nav_server')

        self.cmd_pub    = self.create_publisher(Twist,  '/cmd_vel',    10)
        self.status_pub = self.create_publisher(String, '/nav_status', 10)
        self.actuator_pub = self.create_publisher(String, '/actuator/command', 10)
        self.dock_pub   = self.create_publisher(String, '/dock_status', 10)  # for dashboard

        self.tf_buffer   = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_timer(0.1, self._control_loop)

        # Runtime speeds
        self.nav_speed         = _NAV_SPEED_DEFAULT
        self.nav_rot_speed     = _NAV_SPEED_DEFAULT
        self.obstacle_wait_time = _OBS_WAIT_DEFAULT
        self.obs_front_angle    = 0.0   # rad; live-settable via /obstacle_front_angle
        self.obstacle_enabled   = True  # mirrors dashboard /obstacle_enable toggle

        # Recovery state
        self._obs_wait_start     = None   # float (seconds) when wait began
        self._last_scan          = None   # most recent LaserScan for recovery planning
        self._recover_start_pos  = None   # (x, y) at start of reverse/recover move
        self._recover_target_yaw = None   # map-frame yaw for recovery direction

        # Obstacle smoothing (matches obstacle_avoidance.py)
        self._obs_dist_buf     = deque(maxlen=7)   # temporal median window
        self._obs_enter_cnt    = 0                 # consecutive below-threshold frames
        self._obs_exit_cnt     = 0                 # consecutive clear frames

        # Goal state
        self.state       = IDLE
        self.target_x    = 0.0
        self.target_y    = 0.0
        self.target_yaw  = None
        self.tag_id      = None

        # Obstacle detection
        self.obstacle_ahead = False
        self._clear_count   = 0
        self._CLEAR_NEEDED  = 5

        # Centering / approach counters
        self._center_settled      = 0
        self._approach_confirmed  = 0

        # Backup state
        self.actuator_locked  = False
        self.backup_start_pos = None

        # AprilTag state
        self.tag_seen    = False
        self.tag_id_seen = -1
        self.tag_dist    = 999.0
        self.tag_center  = CAMERA_CENTER_X
        self.tag_size_px = 0.0           # apparent size from /apriltag/size_px
        self.tag_fresh   = False         # True only on a real detection frame
        self.limit_switch = False        # dock limit switch (True = pressed home)

        # ── Live-tunable docking/alignment params (dashboard → /apriltag/align_params) ──
        self.cam_center_x    = CAMERA_CENTER_X
        self.center_tol_px   = 22.0      # ± px considered "centred"
        self.center_turn     = 0.55      # MAX centering rotation (proportional below)
        self.search_turn     = 0.40      # rotation speed while searching for the tag (settable)
        # Forward approach speed once centred (settable; user wants ~0.65–0.70).
        self.approach_fast   = 0.67
        self.approach_slow   = 0.40
        self.approach_vslow  = 0.22      # final crawl near the fit size
        self.slow_dist       = SLOW_DISTANCE
        self.vslow_dist      = VERY_SLOW_DISTANCE
        self.safety_dist     = SAFETY_STOP_DIST
        self.target_fit_px   = 220.0     # tag size (px) at which to slow to a crawl (not a stop)
        self.fit_tol_px      = 25.0      # tolerance band around the crawl size
        self.approach_max_dist = 1.20    # safety cap (m): max forward push if the switch never fires
        self._approach_start_pos = None
        self.center_settle_need = 6      # in-tolerance ticks before approaching (~0.6s)
        self.trigger_actuator   = True   # decision: lock/pickup once aligned & verified
        self.actuator_cmd       = 'PICKUP'
        self._actuator_sent     = False
        self._wrong_tag_count   = 0      # consecutive ticks a wrong tag is seen while docking
        # Settle at the station point before looking for the tag (settable).
        self.dock_pause_sec     = 3.0
        self._arrive_pause_start = None

        qos_be = rclpy.qos.QoSProfile(
            depth=10,
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT)

        self.create_subscription(LaserScan,   '/scan',              self._scan_cb,        qos_be)
        self.create_subscription(Bool,        '/apriltag/seen',     self._tag_seen_cb,    10)
        self.create_subscription(Int32,       '/apriltag/id',       self._tag_id_cb,      10)
        self.create_subscription(Float32,     '/apriltag/distance', self._tag_dist_cb,    10)
        self.create_subscription(Float32,     '/apriltag/center_x', self._tag_center_cb,  10)
        self.create_subscription(Float32,     '/apriltag/size_px',  self._tag_size_cb,    10)
        self.create_subscription(Bool,        '/apriltag/fresh',    self._tag_fresh_cb,   10)
        self.create_subscription(String,      '/apriltag/align_params', self._align_params_cb, 10)
        self.create_subscription(String,      '/actuator/raw_line', self._actuator_cb,    10)
        self.create_subscription(Bool,        '/actuator/limit_switch', self._limit_cb,   10)
        self.create_subscription(PoseStamped, '/goal_pose',         self._goal_cb,        10)
        self.create_subscription(Bool,        '/nav_cancel',        self._cancel_cb,      10)
        self.create_subscription(Bool,        '/obstacle_enable',   self._obs_enable_cb,  10)
        self.create_subscription(Float32,     '/nav_speed',         self._nav_speed_cb,      10)
        self.create_subscription(Float32,     '/nav_rot_speed',     self._nav_rot_speed_cb,  10)
        self.create_subscription(Float32,     '/obstacle_wait_time',self._obs_wait_time_cb,  10)
        self.create_subscription(Float32,     '/obstacle_front_angle',self._obs_front_cb,    10)

        self.get_logger().info('Goal nav server ready — waiting for /goal_pose')
        self._pub_status(IDLE)

    # ------------------------------------------------------------------ #
    # Goal                                                                 #
    # ------------------------------------------------------------------ #

    def _goal_cb(self, msg: PoseStamped):
        self.target_x = msg.pose.position.x
        self.target_y = msg.pose.position.y

        q = msg.pose.orientation
        if abs(q.w) > 0.001 or abs(q.z) > 0.001:
            self.target_yaw = math.atan2(
                2.0 * (q.w * q.z + q.x * q.y),
                1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        else:
            self.target_yaw = None

        # Tag ID is encoded by the dashboard as "tag:<N>" in frame_id
        fid = msg.header.frame_id
        if fid.startswith('tag:'):
            try:
                self.tag_id = int(fid.split(':')[1])
            except (ValueError, IndexError):
                self.tag_id = None
        else:
            self.tag_id = None

        self._reset_state()
        self.cmd_pub.publish(Twist())
        self.state = NAVIGATING

        yaw_str = f' yaw={math.degrees(self.target_yaw):.1f}°' if self.target_yaw else ''
        tag_str = f' tag={self.tag_id}' if self.tag_id else ''
        self.get_logger().info(
            f'New goal: ({self.target_x:.2f}, {self.target_y:.2f}){yaw_str}{tag_str}')
        self._pub_status(NAVIGATING)

    def _obs_enable_cb(self, msg: Bool):
        self.obstacle_enabled = bool(msg.data)
        self.get_logger().info(
            f'Obstacle avoidance {"ENABLED" if self.obstacle_enabled else "DISABLED"} (navigation)')

    def _cancel_cb(self, msg: Bool):
        """Stop navigation immediately (dashboard Start/Stop + E-STOP)."""
        if not msg.data:
            return
        self.get_logger().info('Navigation cancelled — stopping motors.')
        self.cmd_pub.publish(Twist())
        self._reset_state()
        self.state = IDLE
        self._pub_status('STOPPED')

    def _reset_state(self):
        self.obstacle_ahead      = False
        self._clear_count        = 0
        self._center_settled     = 0
        self._approach_confirmed = 0
        self.actuator_locked     = False
        self.backup_start_pos    = None
        self._obs_wait_start     = None
        self._recover_start_pos  = None
        self._recover_target_yaw = None
        self._actuator_sent      = False
        self._wrong_tag_count    = 0
        self._arrive_pause_start = None
        self._approach_start_pos = None
        self.limit_switch        = False

    # ------------------------------------------------------------------ #
    # Sensor callbacks                                                     #
    # ------------------------------------------------------------------ #

    def _scan_cb(self, msg: LaserScan):
        # Always save scan for recovery planning.
        self._last_scan = msg

        # Obstacle avoidance disabled from the dashboard → never flag obstacles.
        if not self.obstacle_enabled:
            self.obstacle_ahead = False
            return

        # Disable obstacle detection during docking and reverse (intentional motion).
        if self.state in (ARRIVED_PAUSE, CREEPING, CENTERING, APPROACHING,
                          UNDER_FRAME, OBSTACLE_REVERSE):
            self.obstacle_ahead = False
            return

        # Beam-COUNT detection + temporal median + count-hysteresis
        # (mirrors obstacle_avoidance.py — stable on partial obstacles)
        FRONT_ANGLE   = self.obs_front_angle   # live-settable (dashboard)
        HALF_WIDTH    = 0.70   # ±40°
        STOP_DIST     = 0.60   # m
        HITS_FRAC     = 0.04   # obstacle must occupy ≥ this fraction of sector beams
        HITS_MIN      = 12     # … and at least this many beams
        EXIT_FACTOR   = 0.5    # release when hits drop below FACTOR×threshold
        ENTER_FRAMES  = 3
        EXIT_FRAMES   = 5

        # Count beams in the front sector closer than STOP_DIST
        dhits = total = 0
        a = msg.angle_min
        for r in msg.ranges:
            if msg.range_min < r < msg.range_max:
                d = abs(a - FRONT_ANGLE)
                if d > math.pi: d = 2.0 * math.pi - d
                if d <= HALF_WIDTH:
                    total += 1
                    if r < STOP_DIST:
                        dhits += 1
            a += msg.angle_increment

        thresh = max(HITS_MIN, int(total * HITS_FRAC))

        # Temporal: median over recent hit counts (rejects spike frames)
        self._obs_dist_buf.append(dhits)
        dh = statistics.median(self._obs_dist_buf)

        # Hysteretic entry/exit on the count
        if self.obstacle_ahead:
            if dh < thresh * EXIT_FACTOR:
                self._obs_exit_cnt += 1
                if self._obs_exit_cnt >= EXIT_FRAMES:
                    self._obs_exit_cnt  = 0
                    self._obs_enter_cnt = 0
                    self.obstacle_ahead = False
            else:
                self._obs_exit_cnt = 0
        else:
            if dh >= thresh:
                self._obs_enter_cnt += 1
                if self._obs_enter_cnt >= ENTER_FRAMES:
                    self._obs_enter_cnt = 0
                    self.obstacle_ahead = True
            else:
                self._obs_enter_cnt = 0

    def _tag_seen_cb(self, msg):   self.tag_seen    = msg.data
    def _tag_id_cb(self, msg):     self.tag_id_seen = msg.data
    def _tag_dist_cb(self, msg):   self.tag_dist    = msg.data
    def _tag_center_cb(self, msg): self.tag_center  = msg.data
    def _tag_size_cb(self, msg):   self.tag_size_px = msg.data
    def _tag_fresh_cb(self, msg):  self.tag_fresh   = msg.data

    def _align_params_cb(self, msg: String):
        """Live docking calibration from the dashboard ("key=value,..")."""
        try:
            for part in msg.data.split(','):
                if not part.strip():
                    continue
                k, v = part.split('='); k = k.strip(); v = v.strip()
                if   k == 'cam_center_x':  self.cam_center_x  = float(v)
                elif k == 'center_tol_px': self.center_tol_px = float(v)
                elif k == 'center_turn':   self.center_turn   = float(v)
                elif k == 'search_turn':   self.search_turn   = float(v)
                elif k == 'approach_fast': self.approach_fast = float(v)
                elif k == 'approach_slow': self.approach_slow = float(v)
                elif k == 'approach_vslow':self.approach_vslow= float(v)
                elif k == 'slow_dist':     self.slow_dist     = float(v)
                elif k == 'vslow_dist':    self.vslow_dist    = float(v)
                elif k == 'safety_dist':   self.safety_dist   = float(v)
                elif k == 'target_fit_px': self.target_fit_px = float(v)
                elif k == 'fit_tol_px':    self.fit_tol_px = float(v)
                elif k == 'approach_max':  self.approach_max_dist = float(v)
                elif k == 'center_settle': self.center_settle_need = int(float(v))
                elif k == 'dock_pause':    self.dock_pause_sec = max(0.0, float(v))
                elif k == 'trigger_actuator': self.trigger_actuator = (v not in ('0','false','False'))
                elif k == 'actuator_cmd':  self.actuator_cmd  = v
            self.get_logger().info(
                f'Align params — center_x={self.cam_center_x} tol={self.center_tol_px} '
                f'fit_px={self.target_fit_px} safety={self.safety_dist} '
                f'actuator={"on:"+self.actuator_cmd if self.trigger_actuator else "off"}')
        except Exception as e:
            self.get_logger().warn(f'Bad /apriltag/align_params "{msg.data}": {e}')

    def _actuator_cb(self, msg: String):
        if msg.data.strip() == 'LOCKED':
            self.get_logger().info('Actuator LOCKED — backing up.')
            self.actuator_locked = True

    def _limit_cb(self, msg: Bool):
        # Dock limit switch — True when the frame is pressed home (DOCKED).
        self.limit_switch = bool(msg.data)

    def _nav_speed_cb(self, msg: Float32):
        self.nav_speed = max(0.05, min(1.0, float(msg.data)))
        self.get_logger().info(f'Nav speed set to {self.nav_speed:.2f}')

    def _nav_rot_speed_cb(self, msg: Float32):
        self.nav_rot_speed = max(0.05, min(1.0, float(msg.data)))
        self.get_logger().info(f'Nav rot speed set to {self.nav_rot_speed:.2f}')

    def _obs_wait_time_cb(self, msg: Float32):
        self.obstacle_wait_time = max(0.5, float(msg.data))
        self.get_logger().info(f'Obstacle wait time set to {self.obstacle_wait_time:.1f}s')

    def _obs_front_cb(self, msg: Float32):
        self.obs_front_angle = float(msg.data)
        self.get_logger().info(
            f'Obstacle front_angle set to {math.degrees(self.obs_front_angle):.0f}°')

    # ------------------------------------------------------------------ #
    # TF                                                                   #
    # ------------------------------------------------------------------ #

    def _get_pose(self):
        """Return (x, y, yaw) in the map frame, or None if TF unavailable."""
        try:
            t   = self.tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time())
            x   = t.transform.translation.x
            y   = t.transform.translation.y
            q   = t.transform.rotation
            yaw = math.atan2(
                2.0 * (q.w * q.z + q.x * q.y),
                1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            return x, y, yaw
        except Exception:
            return None

    # ------------------------------------------------------------------ #
    # Status                                                               #
    # ------------------------------------------------------------------ #

    def _pub_status(self, state: str):
        msg = String()
        msg.data = state
        self.status_pub.publish(msg)

    # ------------------------------------------------------------------ #
    # Main control loop (10 Hz)                                            #
    # ------------------------------------------------------------------ #

    def _control_loop(self):
        if self.state == IDLE:
            return
        self._pub_status(self.state)
        dispatch = {
            NAVIGATING:       self._navigate,
            ARRIVED_PAUSE:    self._arrived_pause,
            CREEPING:         self._creep_forward,
            SPINNING:         self._spin_search,
            CENTERING:        self._center_on_tag,
            APPROACHING:      self._approach_tag,
            UNDER_FRAME:      self._under_frame,
            BACKING_UP:       self._back_up,
            OBSTACLE_REVERSE: self._obstacle_reverse,
            OBSTACLE_RECOVER: self._obstacle_recover,
        }
        dispatch[self.state]()

    # ------------------------------------------------------------------ #
    # States                                                               #
    # ------------------------------------------------------------------ #

    def _navigate(self):
        if self.obstacle_ahead:
            self.cmd_pub.publish(Twist())
            now = self.get_clock().now().nanoseconds * 1e-9
            if self._obs_wait_start is None:
                self._obs_wait_start = now
                self.get_logger().warn(
                    f'OBSTACLE — pausing {self.obstacle_wait_time:.1f}s; will steer around if it stays…')
            elif now - self._obs_wait_start >= self.obstacle_wait_time:
                # Pause elapsed and the object is still there → steer around it
                # (no reverse — just pick the clearest goal-ward gap and go).
                self.get_logger().warn(
                    f'Obstacle persists after {self.obstacle_wait_time:.1f}s — steering around it')
                self._obs_wait_start    = None
                self._recover_start_pos = None
                self._recover_target_yaw = None
                self.state = OBSTACLE_RECOVER
                self._pub_status(OBSTACLE_RECOVER)
            return
        # Obstacle gone — clear timer
        if self._obs_wait_start is not None:
            self.get_logger().info('Obstacle cleared — resuming navigation')
            self._obs_wait_start = None

        pose = self._get_pose()
        if pose is None:
            return

        x, y, yaw = pose
        dx       = self.target_x - x
        dy       = self.target_y - y
        distance = math.hypot(dx, dy)

        self.get_logger().info(
            f'[NAV] pos=({x:.2f},{y:.2f}) dist={distance:.2f} m')

        if distance < 0.25:
            # Reached — align yaw if requested
            if self.target_yaw is not None:
                yaw_err = math.atan2(
                    math.sin(self.target_yaw - yaw),
                    math.cos(self.target_yaw - yaw))
                if abs(yaw_err) > 0.1:
                    cmd = Twist()
                    cmd.angular.z = max(-self.nav_rot_speed,
                                        min(self.nav_rot_speed, self.nav_rot_speed * yaw_err / 0.67))
                    self.cmd_pub.publish(cmd)
                    return

            self.cmd_pub.publish(Twist())
            self.get_logger().info('REACHED destination.')

            if self.tag_id is not None:
                # Settle first, THEN look for the tag, THEN approach slowly.
                self._arrive_pause_start = None
                self.state = ARRIVED_PAUSE
            else:
                self._arrive()
            return

        # Heading-aligned proportional drive
        target_heading = math.atan2(dy, dx)
        heading_error  = math.atan2(
            math.sin(target_heading - yaw),
            math.cos(target_heading - yaw))

        # Scale forward speed to zero when >90° off heading
        heading_factor = max(0.0, 1.0 - abs(heading_error) / (math.pi / 2))
        cmd = Twist()
        cmd.linear.x = self.nav_speed * heading_factor
        if abs(heading_error) > 0.08:
            cmd.angular.z = max(-self.nav_rot_speed,
                                min(self.nav_rot_speed, self.nav_rot_speed * heading_error / 0.8))
        self.cmd_pub.publish(cmd)

    def _arrived_pause(self):
        """Reached the station point: stop and settle for dock_pause_sec, then
        look for the tag. The robot does NOT move forward until the tag is
        detected — if it isn't seen after the pause it rotates in place to find
        it, and only then centres + approaches slowly."""
        self.cmd_pub.publish(Twist())
        now = self.get_clock().now().nanoseconds * 1e-9
        if self._arrive_pause_start is None:
            self._arrive_pause_start = now
            self.get_logger().info(
                f'Arrived — settling {self.dock_pause_sec:.1f}s before detecting tag {self.tag_id}')
            self._pub_dock(f'ARRIVED settling {self.dock_pause_sec:.1f}s')
            return
        if now - self._arrive_pause_start < self.dock_pause_sec:
            return
        self._arrive_pause_start = None
        if self.tag_seen and self.tag_id_seen == self.tag_id:
            self.get_logger().info(f'Tag {self.tag_id} detected — approaching slowly')
            self._pub_dock(f'TAG_DETECTED id={self.tag_id}')
            self.state = CENTERING
        else:
            self.get_logger().info('Tag not seen after pause — rotating to search...')
            self._pub_dock('SEARCHING')
            self.state = SPINNING

    def _creep_forward(self):
        if self.tag_seen and self.tag_id_seen == self.tag_id:
            self.cmd_pub.publish(Twist())
            self.get_logger().info(
                f'Tag {self.tag_id} found while creeping — centering...')
            self.state = CENTERING
            return
        if self.obstacle_ahead:
            self.cmd_pub.publish(Twist())
            self.get_logger().warn('Obstacle while creeping — spinning...')
            self.state = SPINNING
            return
        cmd = Twist()
        cmd.linear.x = APPROACH_VERY_SLOW
        self.cmd_pub.publish(cmd)
        self.get_logger().info(f'[CREEP] searching for tag {self.tag_id}...')

    def _spin_search(self):
        if self.tag_seen and self.tag_id_seen == self.tag_id:
            self.cmd_pub.publish(Twist())
            self.get_logger().info(f'Tag {self.tag_id} found — centering...')
            self.state = CENTERING
            return
        cmd = Twist()
        cmd.angular.z = self.nav_rot_speed   # search at the Go-to-Station rotation speed
        self.cmd_pub.publish(cmd)
        self.get_logger().info(f'[SPIN] searching for tag {self.tag_id}...')

    def _pub_dock(self, text: str):
        self.dock_pub.publish(String(data=text))

    def _center_on_tag(self):
        # ── Station verification: a DIFFERENT tag than this station expects ──
        if (self.tag_seen and self.tag_id is not None
                and self.tag_id_seen != self.tag_id):
            self._wrong_tag_count += 1
            if self._wrong_tag_count >= 10:
                self.get_logger().warn(
                    f'WRONG TAG {self.tag_id_seen} (expected {self.tag_id}) — searching...')
                self._pub_dock(f'WRONG_TAG seen={self.tag_id_seen} expected={self.tag_id}')
                self._wrong_tag_count = 0
            self.state = SPINNING
            return
        if not self.tag_seen or self.tag_id_seen != self.tag_id:
            self.get_logger().warn('Lost tag — spinning...')
            self.state = SPINNING
            return
        self._wrong_tag_count = 0

        error_x = self.tag_center - self.cam_center_x
        # Centred → hold still and count settle ticks, then go forward.
        if abs(error_x) <= self.center_tol_px:
            self.cmd_pub.publish(Twist())
            self._center_settled += 1
            if self._center_settled >= self.center_settle_need:
                self._center_settled = 0
                self._approach_start_pos = None
                self.get_logger().info(f'Centred on tag {self.tag_id} — going forward until limit switch...')
                self._pub_dock(f'CENTERED station={self.tag_id}')
                self.state = APPROACHING
            return

        self._center_settled = 0
        # Only rotate on a FRESH detection — never on a latched/stale centre,
        # which would make it overshoot and "keep spinning".
        if not self.tag_fresh:
            self.cmd_pub.publish(Twist())
            return
        # Proportional rotation using the Go-to-Station ROTATION speed (same as
        # nav), scaled down near centre so it settles instead of oscillating.
        frac = min(1.0, abs(error_x) / 200.0)
        mag  = self.nav_rot_speed * max(0.30, frac)
        cmd = Twist()
        cmd.angular.z = -mag if error_x > 0 else mag
        self.cmd_pub.publish(cmd)
        self.get_logger().info(f'[CENTER] error_x={error_x:.1f}px az={cmd.angular.z:.2f}')

    def _approach_tag(self):
        # ── STOP CONDITION: dock limit switch pressed (DOCKED) ──
        if self.limit_switch:
            self.cmd_pub.publish(Twist())
            self.get_logger().info(f'Limit switch pressed — DOCKED at station {self.tag_id}.')
            self._pub_dock(f'DOCKED station={self.tag_id}')
            self.state = UNDER_FRAME
            return

        # Drive forward until that switch fires. Steer to stay centred WHILE the
        # tag is visible & fresh; once it leaves the close-up FOV, keep going
        # straight (the tag naturally disappears as we press into the frame).
        cmd = Twist()
        # Forward = Go-to-Station NAV speed; crawl (40%) for the final push near the dock.
        near  = self.target_fit_px - 3.0 * self.fit_tol_px
        close = (not self.tag_seen) or (self.target_fit_px > 0 and self.tag_size_px >= near)
        cmd.linear.x = (self.nav_speed * 0.4) if close else self.nav_speed

        if self.tag_seen and self.tag_fresh and self.tag_id_seen == self.tag_id:
            error_x = self.tag_center - self.cam_center_x
            if abs(error_x) > self.center_tol_px:
                frac = min(1.0, abs(error_x) / 200.0)
                mag  = self.nav_rot_speed * max(0.25, frac) * 0.5
                cmd.angular.z = -mag if error_x > 0 else mag

        # Safety cap: never push more than approach_max_dist if the switch never
        # fires (e.g. actuator/switch offline) — stop and report instead of ramming.
        pose = self._get_pose()
        if pose is not None:
            if self._approach_start_pos is None:
                self._approach_start_pos = (pose[0], pose[1])
            pushed = math.hypot(pose[0] - self._approach_start_pos[0],
                                pose[1] - self._approach_start_pos[1])
            if pushed >= self.approach_max_dist:
                self.cmd_pub.publish(Twist())
                self.get_logger().warn(
                    f'Pushed {pushed*100:.0f}cm with no limit switch — stopping '
                    f'(check dock alignment / actuator bridge).')
                self._pub_dock('NO_DOCK no limit switch within max push')
                self.state = IDLE
                self._pub_status(IDLE)
                return

        self.cmd_pub.publish(cmd)
        self.get_logger().info(
            f'[APPROACH→switch] fwd={cmd.linear.x:.2f} size={self.tag_size_px:.0f}px '
            f'seen={self.tag_seen} switch={self.limit_switch}')

    def _under_frame(self):
        self.cmd_pub.publish(Twist())
        # Aligned & verified → trigger the actuator once (if enabled).
        if self.trigger_actuator and not self._actuator_sent:
            self.actuator_pub.publish(String(data=self.actuator_cmd))
            self._actuator_sent = True
            self.get_logger().info(f'Aligned — sent actuator command: {self.actuator_cmd}')
            self._pub_dock(f'ACTUATOR {self.actuator_cmd}')
        if self.actuator_locked:
            self.actuator_locked  = False
            self._actuator_sent   = False
            self.backup_start_pos = None
            self.state            = BACKING_UP

    def _back_up(self):
        pose = self._get_pose()
        if pose is None:
            return

        if self.backup_start_pos is None:
            self.backup_start_pos = (pose[0], pose[1])

        dist = math.hypot(
            pose[0] - self.backup_start_pos[0],
            pose[1] - self.backup_start_pos[1])

        if dist >= BACKUP_DISTANCE:
            self.cmd_pub.publish(Twist())
            self.get_logger().info(f'Backed up {dist * 100:.1f} cm. Done.')
            self._arrive()
            return

        cmd = Twist()
        cmd.linear.x = -BACKUP_SPEED
        self.cmd_pub.publish(cmd)
        self.get_logger().info(f'[BACKUP] {dist * 100:.1f} / 100 cm')

    # ------------------------------------------------------------------ #
    # Obstacle recovery                                                    #
    # ------------------------------------------------------------------ #

    def _obstacle_reverse(self):
        """Back up ~35 cm away from the blocking obstacle."""
        pose = self._get_pose()
        if pose is None:
            cmd = Twist(); cmd.linear.x = -0.20
            self.cmd_pub.publish(cmd)
            return

        if self._recover_start_pos is None:
            self._recover_start_pos = (pose[0], pose[1])

        dist = math.hypot(pose[0] - self._recover_start_pos[0],
                          pose[1] - self._recover_start_pos[1])

        # Stop if something is behind us (rear = scan angle π)
        if self._last_scan is not None:
            rear = self._sector_min_dist(self._last_scan, math.pi, 0.52)
            if rear < 0.20:
                self.cmd_pub.publish(Twist())
                self.get_logger().warn(f'Rear blocked ({rear:.2f}m) — skipping reverse')
                self._recover_start_pos = None
                self.state = OBSTACLE_RECOVER
                self._pub_status(OBSTACLE_RECOVER)
                return

        if dist >= 0.35:
            self.cmd_pub.publish(Twist())
            self.get_logger().info(f'Reversed {dist*100:.0f}cm — scanning for open path')
            self._recover_start_pos = None
            self.state = OBSTACLE_RECOVER
            self._pub_status(OBSTACLE_RECOVER)
            return

        cmd = Twist()
        cmd.linear.x = -max(0.20, self.nav_speed * 0.4)
        self.cmd_pub.publish(cmd)
        self.get_logger().info(f'[REVERSE] {dist*100:.0f}/35 cm')

    def _obstacle_recover(self):
        """Turn toward the most open gap then drive 50 cm, then resume navigation."""
        # Step 1: pick a direction once
        if self._recover_target_yaw is None:
            yaw = self._find_open_direction()
            if yaw is None:
                self.get_logger().warn('No open direction found — retrying navigation')
                self.state = NAVIGATING
                self._pub_status(NAVIGATING)
                return
            self._recover_target_yaw = yaw
            self._recover_start_pos  = None
            self.get_logger().info(
                f'Recovery: turning to {math.degrees(yaw):.0f}° (map frame)')

        pose = self._get_pose()
        if pose is None:
            return
        x, y, cur_yaw = pose

        # Step 2: turn to face open direction
        err = math.atan2(math.sin(self._recover_target_yaw - cur_yaw),
                         math.cos(self._recover_target_yaw - cur_yaw))
        if abs(err) > 0.15:
            cmd = Twist()
            cmd.angular.z = max(-self.nav_rot_speed,
                                min(self.nav_rot_speed,
                                    self.nav_rot_speed * err / 0.67))
            self.cmd_pub.publish(cmd)
            return

        # Step 3: drive 50 cm in that direction
        if self._recover_start_pos is None:
            self._recover_start_pos = (x, y)

        dist = math.hypot(x - self._recover_start_pos[0],
                          y - self._recover_start_pos[1])

        if dist >= 0.50:
            self.cmd_pub.publish(Twist())
            self._recover_target_yaw = None
            self._recover_start_pos  = None
            self.get_logger().info('Recovery move done — retrying navigation')
            self.state = NAVIGATING
            self._pub_status(NAVIGATING)
            return

        # New obstacle in recovery path — re-scan for another gap
        if self.obstacle_ahead:
            self.cmd_pub.publish(Twist())
            self._recover_target_yaw = None
            self._recover_start_pos  = None
            self.get_logger().warn('New obstacle during recovery — picking new direction')
            # Stay in OBSTACLE_RECOVER; next tick will pick a fresh open direction
            return

        cmd = Twist()
        cmd.linear.x = self.nav_speed * 0.5
        self.cmd_pub.publish(cmd)
        self.get_logger().info(f'[RECOVER] {dist*100:.0f}/50 cm')

    # ------------------------------------------------------------------ #
    # Helpers                                                              #
    # ------------------------------------------------------------------ #

    def _sector_min_dist(self, msg: LaserScan, center: float, half: float) -> float:
        """Minimum valid range in scan sector [center ± half] radians."""
        best = float('inf')
        a = msg.angle_min
        for r in msg.ranges:
            if msg.range_min < r < msg.range_max:
                d = abs(a - center)
                if d > math.pi: d = 2.0 * math.pi - d
                if d <= half and r < best:
                    best = r
            a += msg.angle_increment
        return best

    def _find_open_direction(self):
        """Return map-frame yaw toward the clearest 30° sector in the current scan.

        Divides the full 360° scan into 12 sectors.  The two sectors nearest
        to directly backward (|angle| > 150°) are excluded so the robot
        preferentially moves forward/sideways rather than deeper away from goal.
        Returns None if no scan is available.
        """
        if self._last_scan is None:
            return None
        pose = self._get_pose()
        if pose is None:
            return None
        _, _, robot_yaw = pose
        msg = self._last_scan

        N      = 12
        sweep  = 2.0 * math.pi / N   # 30° per sector
        mins   = [float('inf')] * N

        a = msg.angle_min
        for r in msg.ranges:
            if msg.range_min < r < min(msg.range_max, 6.0):
                na = a
                while na >  math.pi: na -= 2.0 * math.pi
                while na < -math.pi: na += 2.0 * math.pi
                idx = int((na + math.pi) / sweep) % N
                if r < mins[idx]:
                    mins[idx] = r
            a += msg.angle_increment

        # Bearing to the goal in the robot's frame (so we prefer gaps that make
        # progress toward the goal rather than just the single most-open gap).
        goal_bearing = None
        pose2 = self._get_pose()
        if pose2 is not None:
            gx, gy, gyaw = pose2
            gb = math.atan2(self.target_y - gy, self.target_x - gx) - gyaw
            while gb >  math.pi: gb -= 2.0 * math.pi
            while gb < -math.pi: gb += 2.0 * math.pi
            goal_bearing = gb

        # A sector is "passable" if it has enough clearance for the robot.
        CLEAR_MIN = max(0.8, self.stop_dist + 0.3) if hasattr(self, 'stop_dist') else 0.9

        best_i, best_score = -1, -1e9
        for i in range(N):
            c = -math.pi + (i + 0.5) * sweep   # sector centre in base_link frame
            if abs(c) > math.radians(150):       # skip backward sectors
                continue
            v = mins[i] if math.isfinite(mins[i]) else 6.0
            if v < CLEAR_MIN:                    # not wide-open enough to enter
                continue
            # Score: reward clearance, penalise turning away from the goal.
            score = v
            if goal_bearing is not None:
                score -= 1.5 * abs(math.atan2(math.sin(c - goal_bearing),
                                              math.cos(c - goal_bearing)))
            if score > best_score:
                best_score, best_i = score, i

        # Fallback: if nothing met the clearance bar, take the single most-open gap.
        if best_i < 0:
            mv = -1.0
            for i in range(N):
                c = -math.pi + (i + 0.5) * sweep
                if abs(c) > math.radians(150):
                    continue
                v = mins[i] if math.isfinite(mins[i]) else 6.0
                if v > mv:
                    mv, best_i = v, i
            if best_i < 0:
                return None

        best_c = -math.pi + (best_i + 0.5) * sweep
        yaw = robot_yaw + best_c
        while yaw >  math.pi: yaw -= 2.0 * math.pi
        while yaw < -math.pi: yaw += 2.0 * math.pi
        return yaw

    def _arrive(self):
        self.cmd_pub.publish(Twist())
        self.state = IDLE
        self._pub_status(IDLE)
        self.get_logger().info('Goal complete — IDLE.')


def main():
    rclpy.init()
    node = GoalNavServer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        # Best-effort stop; context may already be torn down on shutdown.
        try:
            if rclpy.ok():
                node.cmd_pub.publish(Twist())
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
