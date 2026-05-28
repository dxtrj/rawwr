#!/usr/bin/env python3
"""
Standalone actuator + limit switch test.

Requires actuator_uart_bridge to be running first:
  ros2 run thesis_nav actuator_uart_bridge_fixed

Keys:
  1 = pickup_full_bin        (expects: pickup_done)
  2 = drop_bin_at_disposal   (expects: disposal_done)
  3 = pickup_replacement_bin (expects: replacement_pickup_done)
  4 = install_replacement_bin(expects: install_done)
  P = PING
  S = STATUS (query dock state)
  L = LOCK
  U = UNLOCK
  Ctrl+C = quit
"""
import sys
import tty
import termios
import threading
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String

COMMANDS = {
    '1': ('pickup_full_bin',         'pickup_done'),
    '2': ('drop_bin_at_disposal',    'disposal_done'),
    '3': ('pickup_replacement_bin',  'replacement_pickup_done'),
    '4': ('install_replacement_bin', 'install_done'),
    'p': ('PING',                    'pong'),
    's': ('STATUS',                  None),
    'l': ('LOCK',                    'lock_done'),
    'u': ('UNLOCK',                  'unlock_done'),
}

BANNER = """
╔══════════════════════════════════════════════╗
║         ACTUATOR + LIMIT SWITCH TEST         ║
╠══════════════════════════════════════════════╣
║  1  →  pickup_full_bin                       ║
║  2  →  drop_bin_at_disposal                  ║
║  3  →  pickup_replacement_bin                ║
║  4  →  install_replacement_bin               ║
║  P  →  PING                                  ║
║  S  →  STATUS (check limit switch)           ║
║  L  →  LOCK                                  ║
║  U  →  UNLOCK                                ║
║  Ctrl+C  →  quit                             ║
╚══════════════════════════════════════════════╝
"""


class ActuatorTest(Node):
    def __init__(self):
        super().__init__('actuator_test')

        self.cmd_pub = self.create_publisher(String, '/actuator/command', 10)

        self.limit_switch = False
        self.dock_state   = 'UNKNOWN'
        self.last_status  = '—'
        self.sw1          = '?'
        self.sw2          = '?'
        self.lock_state   = '?'

        self.create_subscription(Bool,   '/actuator/limit_switch', self._limit_cb,  10)
        self.create_subscription(String, '/actuator/dock_state',   self._dock_cb,   10)
        self.create_subscription(String, '/actuator/status',       self._status_cb, 10)
        self.create_subscription(String, '/actuator/raw_line',     self._raw_cb,    10)

        self._print_status()

    def _limit_cb(self, msg):
        self.limit_switch = msg.data
        self._print_status()

    def _dock_cb(self, msg):
        self.dock_state = msg.data
        self._print_status()

    def _status_cb(self, msg):
        self.last_status = msg.data
        self._print_status()

    def _raw_cb(self, msg):
        # Parse STATUS,DOCKED,LOCKED,SW1:PRESSED,SW2:RELEASED
        raw = msg.data
        if raw.startswith('STATUS,'):
            parts = raw.split(',')
            for p in parts:
                if p.startswith('SW1:'):
                    self.sw1 = 'ON' if 'PRESSED' in p else 'off'
                elif p.startswith('SW2:'):
                    self.sw2 = 'ON' if 'PRESSED' in p else 'off'
                elif p in ('LOCKED', 'UNLOCKED'):
                    self.lock_state = p
        self._print_status()

    def _print_status(self):
        docked = 'DOCKED' if self.limit_switch else 'not docked'
        sys.stdout.write(
            f'\r  SW1:{self.sw1:<4} SW2:{self.sw2:<4}  '
            f'Dock:{self.dock_state:<12}  '
            f'Servo:{self.lock_state:<10}  '
            f'Status:{self.last_status:<25}   '
        )
        sys.stdout.flush()

    def send(self, command):
        msg = String()
        msg.data = command
        self.cmd_pub.publish(msg)
        sys.stdout.write(f'\n  >> Sent: {command}\n')
        sys.stdout.flush()
        self._print_status()


def spin_thread(node):
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.05)


def main():
    rclpy.init()
    node = ActuatorTest()

    print(BANNER)
    print('Live status (updates on every message):\n')

    t = threading.Thread(target=spin_thread, args=(node,), daemon=True)
    t.start()

    fd = sys.stdin.fileno()
    old_attr = termios.tcgetattr(fd)

    try:
        tty.setraw(fd)
        while rclpy.ok():
            key = sys.stdin.read(1).lower()
            if key == '\x03':
                break
            if key in COMMANDS:
                command, _ = COMMANDS[key]
                node.send(command)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_attr)
        print('\nDone.')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
