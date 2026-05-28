#!/usr/bin/env python3
import threading
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String


ACTUATOR_TIMEOUT = 15.0   # seconds to wait for pickup_done after sending command


class DockActuatorTest(Node):
    def __init__(self):
        super().__init__('dock_actuator_test')

        self.cmd_pub = self.create_publisher(String, '/actuator/command', 10)

        self.dock_state      = 'NOT_DOCKED'
        self.actuator_status = None
        self.sw1 = '?'
        self.sw2 = '?'
        self.lock_state = '?'

        self.create_subscription(String, '/actuator/dock_state', self._dock_cb,   10)
        self.create_subscription(String, '/actuator/status',     self._status_cb, 10)
        self.create_subscription(String, '/actuator/raw_line',   self._raw_cb,    10)

        self._prev_dock = 'NOT_DOCKED'
        self._busy = False

        self.get_logger().info('Dock-actuator test started.')
        self._print_status('Waiting for both limit switches to be pressed...')

    def _dock_cb(self, msg):
        self.dock_state = msg.data.strip()

        if self.dock_state == 'DOCKED' and self._prev_dock != 'DOCKED' and not self._busy:
            self._prev_dock = 'DOCKED'
            threading.Thread(target=self._run_pickup, daemon=True).start()
        elif self.dock_state == 'NOT_DOCKED':
            self._prev_dock = 'NOT_DOCKED'
            if not self._busy:
                self._print_status('Undocked — waiting for both switches to be pressed...')

    def _status_cb(self, msg):
        self.actuator_status = msg.data.strip()

    def _raw_cb(self, msg):
        raw = msg.data
        if raw.startswith('STATUS,'):
            parts = raw.split(',')
            for p in parts:
                if p.startswith('SW1:'):
                    self.sw1 = 'ON ' if 'PRESSED' in p else 'off'
                elif p.startswith('SW2:'):
                    self.sw2 = 'ON ' if 'PRESSED' in p else 'off'
                elif p in ('LOCKED', 'UNLOCKED'):
                    self.lock_state = p

    def _print_status(self, message=''):
        dock = self.dock_state
        print(f'  SW1:{self.sw1}  SW2:{self.sw2}  Dock:{dock:<12}  Servo:{self.lock_state:<10}  {message}')

    def _send(self, command):
        msg = String()
        msg.data = command
        self.cmd_pub.publish(msg)

    def _run_pickup(self):
        self._busy = True
        import time

        self._print_status('>>> DOCKED! Sending pickup_full_bin...')

        self.actuator_status = None
        self._send('pickup_full_bin')

        deadline = time.time() + ACTUATOR_TIMEOUT
        while time.time() < deadline:
            if self.actuator_status == 'pickup_done':
                self._print_status('>>> pickup_done received! Servo LOCKED. Test passed.')
                self._busy = False
                print()
                print('  Now undock the robot (release limit switches) to reset and test again.')
                print()
                return
            if self.actuator_status and 'err' in self.actuator_status.lower():
                self._print_status(f'>>> ERROR from actuator: {self.actuator_status}')
                self._busy = False
                return
            time.sleep(0.05)

        self._print_status(f'>>> TIMEOUT — no pickup_done received after {ACTUATOR_TIMEOUT}s')
        self._busy = False


def main():
    rclpy.init()
    node = DockActuatorTest()
    print()
    print('=== DOCK + ACTUATOR FLOW TEST ===')
    print('Press both limit switches to trigger pickup.')
    print('Ctrl+C to stop.\n')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
