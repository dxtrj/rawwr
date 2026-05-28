#!/usr/bin/env python3

import os
import time
import threading
import collections
import subprocess

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Twist
import yaml


BACKUP_SPEED     = -0.66   # m/s backward (negative x)
BACKUP_TIME      =  2.5    # seconds to reverse out from under frame
DOCKED_TIMEOUT   = 30.0    # seconds to wait for both limit switches pressed
ACTUATOR_TIMEOUT = 15.0    # seconds to wait for actuator confirmation
STEP_PAUSE       =  1.5    # deliberate pause between every step

FRAME_STOPS_YAML  = os.path.join(os.path.dirname(__file__), 'frame_stops.yaml')
SIMPLE_NAV_SCRIPT = '/home/thesis/thesis_ws/simple_nav.py'

STATION_STOP_MAP = {
    'station1_bio': 'approach_station1_bio',
    'station2_bio': 'approach_station2_bio',
}


class MissionNode(Node):
    def __init__(self):
        super().__init__('mission_node')

        self.cmd_pub      = self.create_publisher(Twist,  '/cmd_vel',          10)
        self.actuator_pub = self.create_publisher(String, '/actuator/command',  10)
        self.status_pub   = self.create_publisher(String, '/mission/status',    10)

        self.create_subscription(String, '/full_bin_event',      self.full_bin_cb,        10)
        self.create_subscription(String, '/actuator/dock_state', self.dock_state_cb,      10)
        self.create_subscription(String, '/actuator/status',     self.actuator_status_cb, 10)

        self.dock_state      = 'NOT_DOCKED'
        self.actuator_status = None
        self.nav_proc        = None

        self.event_queue = collections.deque()
        self.queue_lock  = threading.Lock()
        self.is_busy     = False

        with open(FRAME_STOPS_YAML, 'r') as f:
            self.stops = yaml.safe_load(f)

        self.get_logger().info('Mission node ready — waiting for full_bin_event.')

    # ── Callbacks ──────────────────────────────────────────────────────────────

    def full_bin_cb(self, msg: String):
        station = msg.data.strip()
        with self.queue_lock:
            self.event_queue.append(station)
            self.get_logger().info(
                f'Queued full_bin_event: {station} (queue={len(self.event_queue)})')
        if not self.is_busy:
            threading.Thread(target=self._process_queue, daemon=True).start()

    def dock_state_cb(self, msg: String):
        self.dock_state = msg.data.strip()

    def actuator_status_cb(self, msg: String):
        self.actuator_status = msg.data.strip()

    # ── Helpers ────────────────────────────────────────────────────────────────

    def log(self, text: str):
        self.get_logger().info(f'[MISSION] {text}')
        msg = String()
        msg.data = text
        self.status_pub.publish(msg)

    def pause(self):
        time.sleep(STEP_PAUSE)

    def stop_robot(self):
        self.cmd_pub.publish(Twist())

    def backup_from_frame(self):
        self.log('Backing out from under frame (reversing)...')
        cmd = Twist()
        cmd.linear.x = BACKUP_SPEED
        deadline = time.time() + BACKUP_TIME
        while time.time() < deadline:
            self.cmd_pub.publish(cmd)
            time.sleep(0.1)
        self.stop_robot()
        self.pause()

    def navigate_to(self, stop_name: str, dock: bool = True):
        stop = self.stops[stop_name]
        args = [
            'python3', SIMPLE_NAV_SCRIPT,
            str(stop['x']), str(stop['y']), str(stop['yaw_deg']),
        ]
        if dock and 'tag_id' in stop:
            args += ['--tag-id', str(stop['tag_id'])]

        self.log(f'Navigating to {stop_name}...')
        self.nav_proc = subprocess.Popen(args)
        self.nav_proc.wait()
        self.nav_proc = None
        self.log(f'Arrived at {stop_name}.')
        self.pause()

    def wait_for_docked(self) -> bool:
        self.log('Waiting for DOCKED (both limit switches must be pressed)...')
        deadline = time.time() + DOCKED_TIMEOUT
        while time.time() < deadline:
            if self.dock_state == 'DOCKED':
                self.log('DOCKED confirmed.')
                return True
            time.sleep(0.1)
        self.log('TIMEOUT — limit switches not pressed.')
        return False

    def send_actuator(self, command: str, expected: str) -> bool:
        self.actuator_status = None
        self.log(f'Sending actuator command: {command}')
        msg = String()
        msg.data = command
        self.actuator_pub.publish(msg)

        deadline = time.time() + ACTUATOR_TIMEOUT
        while time.time() < deadline:
            if self.actuator_status == expected:
                self.log(f'Actuator confirmed: {expected}')
                return True
            if self.actuator_status and 'err' in self.actuator_status.lower():
                self.log(f'Actuator error: {self.actuator_status}')
                return False
            time.sleep(0.1)
        self.log(f'TIMEOUT waiting for actuator: {expected}')
        return False

    def abort(self, reason: str):
        self.log(f'ABORT — {reason}')
        self.stop_robot()
        if self.nav_proc and self.nav_proc.poll() is None:
            self.nav_proc.terminate()
            self.nav_proc = None
        # Safety: retract actuator before returning
        msg = String()
        msg.data = 'UNLOCK'
        self.actuator_pub.publish(msg)
        time.sleep(1.5)
        self.navigate_to('dock_stop', dock=False)
        self.log('At dock — waiting for human intervention.')

    # ── Mission ────────────────────────────────────────────────────────────────

    def _process_queue(self):
        self.is_busy = True
        while True:
            with self.queue_lock:
                if not self.event_queue:
                    self.is_busy = False
                    return
                station = self.event_queue.popleft()
            self._run_mission(station)

    def _run_mission(self, station: str):
        if station not in STATION_STOP_MAP:
            self.log(f'Unknown station: {station} — skipping.')
            return

        approach_stop = STATION_STOP_MAP[station]

        try:
            # M1 — Navigate to station alignment stop
            self.log('=== M1: Navigating to station alignment stop ===')
            self.pause()
            self.navigate_to(approach_stop, dock=True)

            # M2 — Both limit switches pressed → lock full bin → back out
            self.log('=== M2: Locking full bin ===')
            self.pause()
            if not self.wait_for_docked():
                self.abort('Limit switches not pressed at station (M2)')
                return
            self.pause()
            if not self.send_actuator('pickup_full_bin', 'pickup_done'):
                self.abort('pickup_full_bin failed (M2)')
                return
            self.pause()
            self.backup_from_frame()

            # M3 — Navigate to disposal → both switches pressed → drop bin → back out
            self.log('=== M3: Navigating to disposal → dropping bin ===')
            self.pause()
            self.navigate_to('approach_disposal', dock=True)
            if not self.wait_for_docked():
                self.abort('Limit switches not pressed at disposal (M3)')
                return
            self.pause()
            if not self.send_actuator('drop_bin_at_disposal', 'disposal_done'):
                self.abort('drop_bin_at_disposal failed (M3)')
                return
            self.pause()
            self.backup_from_frame()

            # M4 — Navigate to replacement → both switches pressed → lock replacement → back out
            self.log('=== M4: Navigating to replacement → locking replacement bin ===')
            self.pause()
            self.navigate_to('approach_replacement', dock=True)
            if not self.wait_for_docked():
                self.abort('Limit switches not pressed at replacement (M4)')
                return
            self.pause()
            if not self.send_actuator('pickup_replacement_bin', 'replacement_pickup_done'):
                self.abort('pickup_replacement_bin failed (M4)')
                return
            self.pause()
            self.backup_from_frame()

            # M5 — Return to station → both switches pressed → release replacement into rack → back out
            self.log('=== M5: Returning to station → installing replacement bin ===')
            self.pause()
            self.navigate_to(approach_stop, dock=True)
            if not self.wait_for_docked():
                self.abort('Limit switches not pressed at station for install (M5)')
                return
            self.pause()
            if not self.send_actuator('install_replacement_bin', 'install_done'):
                self.abort('install_replacement_bin failed (M5)')
                return
            self.pause()
            self.backup_from_frame()

            # M6 — Return to dock and idle
            self.log('=== M6: Returning to dock ===')
            self.pause()
            self.navigate_to('dock_stop', dock=False)
            self.log('Mission complete. Robot idle at dock.')

        except Exception as exc:
            self.abort(f'Exception: {exc}')


def main(args=None):
    rclpy.init(args=args)
    node = MissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.stop_robot()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
